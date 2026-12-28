import math
def inverse(v, w, radius, separation):
    """Wanted robot motion (v m/s, w rad/s) -> wheel speeds (rad/s)."""
    left = (v - w * separation / 2.0) / radius
    right = (v + w * separation / 2.0) / radius
    return left, right


def forward(left, right, radius, separation):
    """Wheel speeds (rad/s) -> robot motion (v, w)."""
    v = radius * (right + left) / 2.0
    w = radius * (right - left) / separation
    return v, w


def integrate(pose, v, w, dt):
    """Move the pose (x, y, yaw) forward by dt seconds."""
    x, y, yaw = pose
    mid = yaw + w * dt / 2.0          # the average heading is more accurate
    x += v * math.cos(mid) * dt
    y += v * math.sin(mid) * dt
    yaw += w * dt
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw))
