import math

L2 = 135.0
L3 = 147.0
L4 = 60.0
OFFSET = 68.0


def forward_kinematics(j1, j2, j3, j4):
    t1 = math.radians(j1)
    t2 = math.radians(j2)
    t3 = math.radians(j3)

    inner = 49 * math.cos(t2 + t3) + 45 * math.sin(t2) + 20
    x = 3 * math.cos(t1) * inner
    y = 3 * math.sin(t1) * inner
    z = 135 * math.cos(t2) - 147 * math.sin(t2 + t3) + 68
    r = j1 + j4

    return (x, y, z, r)


def inverse_kinematics(x, y, z, r):
    h = z - OFFSET
    d = math.sqrt(x**2 + y**2) - L4
    c = math.sqrt(d**2 + h**2)
    alpha = math.atan2(d, h)

    cos_arg = (L2**2 + c**2 - L3**2) / (2 * L2 * c)
    sin_arg = (L2**2 + L3**2 - c**2) / (2 * L2 * L3)

    if not (-1.0 <= cos_arg <= 1.0):
        raise ValueError(f"Pose is outside reachable workspace (cos_arg={cos_arg:.4f})")
    if not (-1.0 <= sin_arg <= 1.0):
        raise ValueError(f"Pose is outside reachable workspace (sin_arg={sin_arg:.4f})")

    t1 = math.atan2(y, x)
    t2 = alpha - math.acos(cos_arg)
    t3 = math.asin(sin_arg)
    t4 = math.radians(r) - t1

    return (
        math.degrees(t1),
        math.degrees(t2),
        math.degrees(t3),
        math.degrees(t4)
    )

def is_pose_valid(x, y, z, r):
    try:
        inverse_kinematics(x, y, z, r)
        return True
    except ValueError:
        return False
