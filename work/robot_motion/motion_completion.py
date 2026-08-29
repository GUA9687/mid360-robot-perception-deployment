"""Pure navigation-completion checks shared by the live robot helper and tests."""

import math


SUCCESS_STATES = {"success", "succeeded", "arrived", "finish", "finished"}


def _wrapped_angle_error(current, target):
    return math.atan2(math.sin(current - target), math.cos(current - target))


def navigation_completion_allowed(
    *,
    state,
    state_seen,
    goal_accepted_at,
    current_pose,
    target_pose,
    xy_tolerance=0.05,
    yaw_tolerance=0.08,
):
    """Return true only for a post-acceptance success at the requested pose."""
    if str(state or "").strip().lower() not in SUCCESS_STATES:
        return False
    if float(state_seen) < float(goal_accepted_at):
        return False
    current_x, current_y, current_yaw = (float(value) for value in current_pose)
    target_x, target_y, target_yaw = (float(value) for value in target_pose)
    planar_error = math.hypot(current_x - target_x, current_y - target_y)
    yaw_error = abs(_wrapped_angle_error(current_yaw, target_yaw))
    return planar_error <= float(xy_tolerance) and yaw_error <= float(yaw_tolerance)
