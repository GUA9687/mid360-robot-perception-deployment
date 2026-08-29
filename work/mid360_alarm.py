"""Alarm event, acknowledgement, mute, sound, and JSONL output boundary."""

from dataclasses import dataclass, replace
import json
from pathlib import Path

try:
    from mid360_geofence import SafetySnapshot
except ModuleNotFoundError:
    from work.mid360_geofence import SafetySnapshot


@dataclass(frozen=True)
class AlarmSnapshot:
    timestamp: float
    safety_state: str
    alarm_active: bool
    alarm_id: str | None
    acknowledged: bool
    muted: bool
    event_log_healthy: bool
    event_log_error: str
    safety: dict

    def as_dict(self):
        return {
            "timestamp": self.timestamp,
            "safety_state": self.safety_state,
            "alarm_active": self.alarm_active,
            "alarm_id": self.alarm_id,
            "acknowledged": self.acknowledged,
            "muted": self.muted,
            "event_log_healthy": self.event_log_healthy,
            "event_log_error": self.event_log_error,
            "safety": self.safety,
        }


class JsonlEventWriter:
    """Append exactly one JSON object per alarm event."""

    def __init__(self, path):
        self.path = Path(path)

    def __call__(self, event):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.open("a", encoding="utf-8", newline="\n") as stream:
            stream.write(json.dumps(event, ensure_ascii=False, sort_keys=True) + "\n")


def windows_alarm_sound(_alarm_id):
    try:
        import winsound

        winsound.MessageBeep(winsound.MB_ICONHAND)
    except (ImportError, RuntimeError):
        return


class AlarmManager:
    """Preserve geometry while managing human-facing alarm side effects."""

    def __init__(self, event_writer, sound_player=windows_alarm_sound, initial_counter=0):
        if not callable(event_writer) or not callable(sound_player):
            raise ValueError("event_writer and sound_player must be callable")
        if isinstance(initial_counter, bool) or not isinstance(initial_counter, int) or initial_counter < 0:
            raise ValueError("initial_counter must be a non-negative integer")
        self._event_writer = event_writer
        self._sound_player = sound_player
        self._counter = initial_counter
        self._active = False
        self._alarm_id = None
        self._acknowledged = False
        self._muted = False
        self._event_log_healthy = True
        self._event_log_error = ""
        self._current = None

    @property
    def current(self):
        return self._current

    def _emit(self, event, timestamp):
        payload = {
            "event": event,
            "timestamp": float(timestamp),
            "alarm_id": self._alarm_id,
            "acknowledged": self._acknowledged,
            "muted": self._muted,
        }
        try:
            self._event_writer(payload)
            self._event_log_healthy = True
            self._event_log_error = ""
        except Exception as error:
            self._event_log_healthy = False
            self._event_log_error = str(error)

    def _snapshot(self, safety):
        self._current = AlarmSnapshot(
            timestamp=float(safety.timestamp),
            safety_state=safety.state.value,
            alarm_active=bool(safety.alarm_active),
            alarm_id=self._alarm_id,
            acknowledged=bool(self._acknowledged),
            muted=bool(self._muted),
            event_log_healthy=bool(self._event_log_healthy),
            event_log_error=self._event_log_error,
            safety=safety.as_dict(),
        )
        return self._current

    def consume(self, safety):
        if not isinstance(safety, SafetySnapshot):
            raise ValueError("safety must be SafetySnapshot")
        if safety.alarm_active and not self._active:
            self._counter += 1
            self._alarm_id = f"alarm-{self._counter:06d}"
            self._active = True
            self._acknowledged = False
            self._emit("triggered", safety.timestamp)
            if not self._muted:
                self._sound_player(self._alarm_id)
        elif not safety.alarm_active and self._active:
            self._emit("recovered", safety.timestamp)
            self._active = False
        return self._snapshot(safety)

    def acknowledge(self, alarm_id, timestamp):
        if not self._active or alarm_id != self._alarm_id:
            raise ValueError("alarm_id is not the active alarm")
        self._acknowledged = True
        self._emit("acknowledged", timestamp)
        self._current = replace(
            self._current,
            acknowledged=True,
            event_log_healthy=self._event_log_healthy,
            event_log_error=self._event_log_error,
        )
        return self._current

    def set_muted(self, muted, timestamp):
        if not isinstance(muted, bool):
            raise ValueError("muted must be boolean")
        self._muted = muted
        self._emit("muted" if muted else "unmuted", timestamp)
        if self._current is not None:
            self._current = replace(
                self._current,
                muted=muted,
                event_log_healthy=self._event_log_healthy,
                event_log_error=self._event_log_error,
            )
        return self._current
