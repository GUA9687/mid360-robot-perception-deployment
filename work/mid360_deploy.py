"""User-facing deployment commands for a new Mid-360 monitoring site."""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import statistics
import sys
import uuid
import xmlrpc.client

try:
    from ros1_topic_probe import probe_pointcloud
except ModuleNotFoundError:
    from work.ros1_topic_probe import probe_pointcloud


POINTCLOUD2_TYPE = "sensor_msgs/PointCloud2"
SITE_ID_PATTERN = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}$")
REQUIRED_FIELDS = {"x", "y", "z"}
MIN_RATE_HZ = 8.0


class PreflightError(RuntimeError):
    """One stable, user-facing preflight failure."""

    def __init__(self, code, message):
        super().__init__(str(message))
        self.code = str(code)


def discover_pointcloud_source(
    master_uri,
    publisher_node,
    topic,
    *,
    server_proxy_factory=xmlrpc.client.ServerProxy,
):
    """Resolve and type-check one ROS1 PointCloud2 publisher through the master."""
    try:
        master = server_proxy_factory(str(master_uri))
        published = master.getPublishedTopics("/mid360_deploy_preflight", "")
    except Exception as error:
        raise PreflightError(
            "ROS_MASTER_UNREACHABLE", f"Cannot connect to {master_uri}: {error}"
        ) from error
    if not isinstance(published, (list, tuple)) or len(published) < 3 or published[0] != 1:
        raise PreflightError("ROS_MASTER_UNREACHABLE", str(published))
    topic_types = {str(name): str(type_name) for name, type_name in published[2]}
    if topic not in topic_types:
        raise PreflightError("TOPIC_NOT_FOUND", f"Topic {topic} was not found")
    if topic_types[topic] != POINTCLOUD2_TYPE:
        raise PreflightError(
            "TOPIC_TYPE_MISMATCH",
            f"Expected {POINTCLOUD2_TYPE}, received {topic_types[topic]}",
        )
    try:
        lookup = master.lookupNode("/mid360_deploy_preflight", str(publisher_node))
    except Exception as error:
        raise PreflightError(
            "PUBLISHER_NOT_FOUND", f"Cannot resolve {publisher_node}: {error}"
        ) from error
    if not isinstance(lookup, (list, tuple)) or len(lookup) < 3 or lookup[0] != 1:
        raise PreflightError(
            "PUBLISHER_NOT_FOUND", f"Node {publisher_node} was not found"
        )
    return {
        "node_uri": str(lookup[2]),
        "message_type": topic_types[topic],
    }


def atomic_write_json(path, payload):
    """Write deterministic UTF-8 JSON and replace the target atomically."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(f".{target.name}.{uuid.uuid4().hex}.tmp")
    try:
        temporary.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, target)
    finally:
        if temporary.exists():
            temporary.unlink()


def _validate_probe_report(report, samples):
    point_counts = [int(value) for value in report.get("point_counts", ())]
    if len(point_counts) != samples:
        raise PreflightError(
            "POINTCLOUD_TIMEOUT",
            f"Expected {samples} frames, received {len(point_counts)}",
        )
    fields = {
        str(value.get("name"))
        for value in report.get("first_message", {}).get("fields", ())
        if isinstance(value, dict)
    }
    missing = sorted(REQUIRED_FIELDS - fields)
    if missing:
        raise PreflightError(
            "REQUIRED_FIELDS_MISSING", f"Missing fields: {', '.join(missing)}"
        )
    if not point_counts or min(point_counts) <= 0:
        raise PreflightError("EMPTY_POINTCLOUD", "One or more frames contain no points")
    rate = report.get("observed_rate_hz")
    if rate is None or float(rate) < MIN_RATE_HZ:
        raise PreflightError(
            "POINTCLOUD_RATE_LOW", f"Observed rate {rate!r} Hz is below {MIN_RATE_HZ} Hz"
        )
    return point_counts, fields


def run_preflight(
    site,
    master_uri,
    publisher_node,
    topic,
    samples,
    output_root,
    *,
    discover=discover_pointcloud_source,
    probe=probe_pointcloud,
):
    """Run Step 1 and publish all three outputs only after validation passes."""
    site = str(site)
    if SITE_ID_PATTERN.fullmatch(site) is None:
        raise PreflightError(
            "INVALID_SITE_ID",
            "Site ID must contain lowercase letters, digits, '-' or '_'",
        )
    if isinstance(samples, bool) or not isinstance(samples, int) or samples < 2:
        raise PreflightError("INVALID_SAMPLE_COUNT", "Samples must be an integer >= 2")
    output_root = Path(output_root)
    output_root.mkdir(parents=True, exist_ok=True)
    stage = output_root / f".{site}.preflight-{uuid.uuid4().hex}"
    stage.mkdir()
    snapshot_stage = stage / "preflight_snapshot.npz"
    try:
        source = discover(master_uri, publisher_node, topic)
        try:
            probe_report = probe(
                source["node_uri"], topic, samples, snapshot_stage
            )
        except PreflightError:
            raise
        except Exception as error:
            raise PreflightError("POINTCLOUD_TIMEOUT", str(error)) from error
        point_counts, fields = _validate_probe_report(probe_report, samples)
        if not snapshot_stage.is_file():
            raise PreflightError("SNAPSHOT_MISSING", "Probe did not create a snapshot")

        first_message = probe_report["first_message"]
        report = {
            "schema": "mid360-preflight-v1",
            "result": "PASS",
            "site_id": site,
            "topic": str(topic),
            "message_type": source["message_type"],
            "frames_requested": samples,
            "frames_received": len(point_counts),
            "observed_rate_hz": float(probe_report["observed_rate_hz"]),
            "min_interval_s": probe_report.get("min_interval_s"),
            "max_interval_s": probe_report.get("max_interval_s"),
            "points_per_frame_min": min(point_counts),
            "points_per_frame_median": statistics.median(point_counts),
            "points_per_frame_max": max(point_counts),
            "frame_id": first_message.get("frame_id"),
            "fields": sorted(fields),
            "point_step": first_message.get("point_step"),
            "snapshot": "preflight_snapshot.npz",
        }
        site_config = {
            "schema": "mid360-site-v1",
            "site_id": site,
            "pointcloud": {
                "master_uri": str(master_uri),
                "publisher_node": str(publisher_node),
                "topic": str(topic),
                "message_type": source["message_type"],
            },
        }
        atomic_write_json(stage / "preflight_report.json", report)
        atomic_write_json(stage / "site.json", site_config)

        site_dir = output_root / site
        site_dir.mkdir(parents=True, exist_ok=True)
        for name in ("preflight_snapshot.npz", "preflight_report.json", "site.json"):
            os.replace(stage / name, site_dir / name)
        return report
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    preflight = commands.add_parser(
        "preflight", help="verify and save one Mid-360 PointCloud2 input"
    )
    preflight.add_argument("--site", required=True)
    preflight.add_argument("--master-uri", required=True)
    preflight.add_argument("--publisher-node", required=True)
    preflight.add_argument("--topic", required=True)
    preflight.add_argument("--samples", type=int, default=30)
    preflight.add_argument("--output-root", type=Path, default=Path("outputs/sites"))
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        report = run_preflight(
            args.site,
            args.master_uri,
            args.publisher_node,
            args.topic,
            args.samples,
            args.output_root,
        )
    except PreflightError as error:
        print(f"[FAIL] {error.code}\n{error}", file=sys.stderr)
        return 2
    print("[PASS] Mid-360 point cloud is ready")
    print(f"Site:             {report['site_id']}")
    print(f"Topic:            {report['topic']}")
    print(f"Frames received:  {report['frames_received']}/{report['frames_requested']}")
    print(f"Observed rate:    {report['observed_rate_hz']:.2f} Hz")
    print(f"Points per frame: {report['points_per_frame_median']}")
    print(f"Report:           outputs/sites/{report['site_id']}/preflight_report.json")
    print(
        "Next:             python work/mid360_deploy.py "
        f"capture-background --site {report['site_id']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
