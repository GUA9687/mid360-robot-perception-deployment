# Review package: first Mid-360 foreground difference

The workspace is not a Git repository. Review the complete current contents of these task files directly:

- Requirements: `work/sdd/foreground_diff/task-brief.md`
- Implementer report: `work/sdd/foreground_diff/task-report.md`
- Production: `work/mid360_foreground.py`
- Tests: `work/test_mid360_foreground.py`

Relevant unchanged interfaces:

- `work/mid360_background.py`
- `work/ros1_topic_probe.py`
- `work/mid360_matplotlib_viewer.py`

Review separately:

1. Spec compliance for all pure APIs, validations, field preservation, summary, NPZ and CLI contract.
2. Code quality/correctness, especially Chebyshev margin semantics, negative voxel coordinates, int range/NaN handling, empty foreground, malformed metadata and complexity for margin 1.

Do not edit files, connect devices or execute the CLI on real artifacts. Write the full review to `work/sdd/foreground_diff/task-review.md`; return only verdicts and finding counts.
