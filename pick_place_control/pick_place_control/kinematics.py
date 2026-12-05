"""Simple 4-DOF arm: base yaw, shoulder, elbow and wrist pitch.
All distances are in metres; all angles are in radians.
"""
import math

BASE = 0.2
L1 = 0.15
L2 = 0.09
L3 = 0.06
TOOL = 0.110


def fk(angles):
    """Joint angles -> tip position (x, y, z)."""
    q1, q2, q3, q4 = angles
    a = q2 + q3
    b = a + q4
    r = L1 * math.cos(q2) + L2 * math.cos(a) + (L3 + TOOL) * math.cos(b)
    z = BASE + L1 * math.sin(q2) + L2 * math.sin(a) + (L3 + TOOL) * math.sin(b)
    return r * math.cos(q1), r * math.sin(q1), z


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def ik(x, y, z, lower=None, upper=None):
    """Tip position -> four angles. Try downward tool pitches, then others."""
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError('Invalid target coordinates')
    if lower is None:
        lower = [-math.pi] * 4
    if upper is None:
        upper = [math.pi] * 4
    r = math.hypot(x, y)
    if r < 1e-6:
        raise ValueError('Target lies on the base yaw singularity')
    q1 = math.atan2(y, x)
    # Orientation is optional in Lab 3. Choose a reachable tool pitch.
    pitches = [-90, -60, -45, -30, 0, 30, 45, 60, 90]
    pitches += [p for p in range(-180, 180, 5) if p not in pitches]
    for degrees in pitches:
        pitch = math.radians(degrees)
        # Remove the last link and tool to find the wrist centre.
        rw = r - (L3 + TOOL) * math.cos(pitch)
        zw = z - BASE - (L3 + TOOL) * math.sin(pitch)
        d = (rw**2 + zw**2 - L1**2 - L2**2) / (2 * L1 * L2)
        # Outside the workspace or at an elbow singularity.
        if abs(d) >= 1.0 - 1e-9:
            continue
        for q3 in (math.acos(d), -math.acos(d)):
            q2 = math.atan2(zw, rw) - math.atan2(L2 * math.sin(q3), L1 + L2 * math.cos(q3))
            q4 = pitch - q2 - q3
            angles = [wrap(q) for q in (q1, q2, q3, q4)]
            if all(lo <= q <= hi for q, lo, hi in zip(angles, lower, upper)):
                return angles
    raise ValueError('No reachable, non-singular IK solution within joint limits')
