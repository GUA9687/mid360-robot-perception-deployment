"""FastAPI and latest-only WebSocket boundary for Mid-360 dashboard state."""

import asyncio
import copy
from contextlib import asynccontextmanager
import json
from pathlib import Path
import time

from fastapi import Body, FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

try:
    from mid360_qr_targets import get_qr_target, qr_targets_payload
    from mid360_robot_control import StopReason
except ModuleNotFoundError:
    from work.mid360_qr_targets import get_qr_target, qr_targets_payload
    from work.mid360_robot_control import StopReason


def _read_events(path, limit):
    path = Path(path)
    if not path.exists():
        return {"events": [], "invalid_lines": 0, "healthy": True}
    events = []
    invalid = 0
    try:
        for line in path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            try:
                value = json.loads(line)
            except json.JSONDecodeError:
                invalid += 1
                continue
            if isinstance(value, dict):
                events.append(value)
            else:
                invalid += 1
    except OSError as error:
        return {
            "events": [],
            "invalid_lines": 0,
            "healthy": False,
            "error": str(error),
        }
    return {"events": events[-limit:], "invalid_lines": invalid, "healthy": True}


def create_app(engine, web_directory, config_manager=None, robot_control=None):
    """Create the same-origin monitoring and bounded robot-control app."""
    web_directory = Path(web_directory)
    index_path = web_directory / "index.html"
    if not index_path.is_file():
        raise ValueError("web directory must contain index.html")

    @asynccontextmanager
    async def lifespan(_app):
        engine.start()
        try:
            yield
        finally:
            engine.stop()

    app = FastAPI(title="Mid-360 Monitoring Dashboard", lifespan=lifespan)
    app.state.engine = engine
    app.state.config_manager = config_manager

    @app.middleware("http")
    async def development_no_cache(request, call_next):
        response = await call_next(request)
        if request.url.path == "/" or request.url.path.startswith("/static/"):
            response.headers["Cache-Control"] = "no-store, max-age=0"
        return response

    app.mount("/static", StaticFiles(directory=web_directory), name="static")

    @app.get("/", include_in_schema=False)
    async def index():
        return FileResponse(index_path, media_type="text/html")

    @app.get("/api/health")
    async def health():
        snapshot = engine.store.latest()
        return {
            "status": "ok" if snapshot is not None else "starting",
            "source": getattr(engine, "source", "unknown"),
            "sequence": None if snapshot is None else snapshot["sequence"],
            "health": None if snapshot is None else snapshot.get("health"),
            "last_error": getattr(engine,"last_error",None) or None,
        }

    @app.get("/api/state")
    async def state():
        snapshot = engine.store.latest()
        if snapshot is None:
            raise HTTPException(status_code=503, detail="monitoring state is not ready")
        return snapshot

    @app.get("/api/site-map")
    async def site_map():
        value = getattr(engine, "site_map", None)
        if value is None:
            raise HTTPException(status_code=503, detail="site map is not ready")
        return copy.deepcopy(value)

    @app.get("/api/events")
    async def events(limit: int = Query(default=50, ge=1, le=200)):
        return _read_events(engine.events_path, limit)

    def require_control():
        if robot_control is None:
            raise HTTPException(status_code=503, detail="robot control is unavailable")
        return robot_control

    @app.get("/api/qr-points")
    async def qr_points():
        return qr_targets_payload()

    @app.get("/api/robot/status")
    async def robot_status():
        return require_control().snapshot().to_dict()

    @app.post("/api/robot/goto", status_code=202)
    async def robot_goto(payload: dict = Body(...)):
        if set(payload) != {"code_id"}:
            raise HTTPException(status_code=400, detail="goto accepts only code_id")
        try:
            get_qr_target(payload["code_id"])
            result = require_control().request_goto(payload["code_id"], now=time.monotonic())
        except (KeyError, TypeError, ValueError) as error:
            raise HTTPException(status_code=400, detail=str(error)) from error
        if not result.accepted:
            status = 409 if result.error == "NAVIGATION_ALREADY_ACTIVE" else 400
            raise HTTPException(status_code=status, detail=result.error)
        return {"accepted": True, "code_id": payload["code_id"]}

    @app.post("/api/robot/stop", status_code=202)
    async def robot_stop(payload: dict = Body(default={"reason": "MANUAL"})):
        if set(payload) != {"reason"}:
            raise HTTPException(status_code=400, detail="stop accepts only reason")
        try:
            reason = StopReason(payload["reason"])
        except (TypeError, ValueError) as error:
            raise HTTPException(status_code=400, detail="unknown stop reason") from error
        result = require_control().request_stop(reason, now=time.monotonic())
        return {"accepted": bool(result.accepted), "reason": reason.value}

    @app.post("/api/robot/enable", status_code=202)
    async def robot_enable():
        result = require_control().request_enable(now=time.monotonic())
        if not result.accepted:
            raise HTTPException(status_code=400, detail=result.error)
        return {"accepted": True}

    if config_manager is not None:
        def current_xy():
            snapshot = engine.store.latest()
            if snapshot is None:
                return None
            tracking = snapshot.get("tracking", {})
            if tracking.get("state") != "TRACKING":
                return None
            return tracking.get("training_xy")

        @app.get("/api/geofence")
        async def geofence():
            return config_manager.current_payload()

        @app.post("/api/geofence/preview")
        async def preview(payload: dict = Body(...)):
            try:
                return config_manager.preview(
                    payload["polygon_vertices"], current_xy=current_xy()
                )
            except (KeyError, TypeError, ValueError) as error:
                raise HTTPException(status_code=400, detail=str(error)) from error

        @app.put("/api/geofence")
        async def save_geofence(request: Request, payload: dict = Body(...)):
            try:
                source_ip = "unknown" if request.client is None else request.client.host
                return config_manager.save(
                    payload["polygon_vertices"], source_ip=source_ip
                )
            except (KeyError, TypeError, ValueError, OSError) as error:
                raise HTTPException(status_code=400, detail=str(error)) from error

    @app.websocket("/ws/monitor")
    async def monitor(websocket: WebSocket):
        await websocket.accept()
        sequence = -1
        try:
            current = engine.store.latest()
            if current is None:
                current = await asyncio.to_thread(
                    engine.store.wait_for_sequence, sequence, 2.0
                )
            if current is not None:
                await websocket.send_json(current)
                sequence = current["sequence"]
            while True:
                newest = await asyncio.to_thread(
                    engine.store.wait_for_sequence, sequence, 1.0
                )
                if newest is None:
                    continue
                await websocket.send_json(newest)
                sequence = newest["sequence"]
        except WebSocketDisconnect:
            return

    return app
