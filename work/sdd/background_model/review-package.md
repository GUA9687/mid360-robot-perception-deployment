# Review package: Mid-360 background model task

This workspace is not a Git repository, so there is no commit range or Git diff. The task created only the following production/test files; review their complete current contents directly:

- `work/mid360_background.py`
- `work/ros1_background_capture.py`
- `work/test_mid360_background.py`
- `work/test_ros1_background_capture.py`

Requirements:

- `work/sdd/background_model/task-brief.md`

Implementer evidence and concerns:

- `work/sdd/background_model/task-report.md`

Existing dependencies/interfaces that must remain compatible:

- `work/ros1_topic_probe.py`
- `work/test_ros1_pointcloud_decode.py`
- `work/mid360_matplotlib_viewer.py`

Review both axes separately:

1. Spec compliance: every required API, validation, archive contract, read-only capture boundary and JSON summary.
2. Code quality/correctness: voxel counting, structured dtype preservation, resource cleanup, malformed inputs, deterministic ordering and realistic 300-frame memory behavior.

Do not edit any file. Write the full review to `work/sdd/background_model/task-review.md` and return only the two verdicts plus finding counts.
