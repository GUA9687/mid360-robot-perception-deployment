# Review package: Mid-360 Rerun viewer prototype

Non-Git projectless workspace; review complete files directly.

- Requirements: `work/sdd/rerun_viewer/task-brief.md`
- Implementer report: `work/sdd/rerun_viewer/task-report.md`
- Production: `work/mid360_rerun_pipeline.py`
- Production CLI: `work/mid360_rerun_viewer.py`
- Tests: `work/test_mid360_rerun_pipeline.py`
- Tests: `work/test_mid360_rerun_viewer.py`
- User guide: `work/README_RERUN_zh.md`
- RRD smoke artifact: `outputs/pointcloud/mid360_rerun_smoke_5frames.rrd`

Relevant existing interfaces:

- `work/ros1_topic_probe.py`
- `work/ros1_background_capture.py`
- `work/mid360_background.py`
- `work/mid360_foreground.py`
- `outputs/pointcloud/mid360_ground_frame_transform.json`

Review separately:

1. Spec compliance for pure contracts, layer semantics, CLI modes, Rerun 0.36.3 setup, live cleanup and exact output summary.
2. Code quality/correctness: transform orientation/units, 500 ms retention boundary, avoiding point-timestamp unit assumptions, lazy Rerun import, RRD save-before-log, web server ordering/lifetime, binary size/memory behavior and security of bind defaults.

Do not edit files, connect devices, open native/web viewer, or repeat the same full tests. You may statically inspect the RRD existence/size. Write full review to `work/sdd/rerun_viewer/task-review.md`; return verdicts and Critical/Important/Minor counts only.
