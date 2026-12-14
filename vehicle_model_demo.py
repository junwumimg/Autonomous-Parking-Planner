
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

# Vehicle parameters
L = 2.8
WIDTH = 1.8
LF = 3.3
LB = 1.0
MAX_STEER = np.deg2rad(30)

def normalize_angle(yaw):
    return (yaw + np.pi) % (2 * np.pi) - np.pi


def move(x, y, yaw, distance, steer):
    x_new = x + distance * np.cos(yaw)
    y_new = y + distance * np.sin(yaw)

    yaw_new = normalize_angle(
        yaw + distance * np.tan(steer) / L
    )

    return x_new, y_new, yaw_new

def park_lot(x11, y11, x22, y22, x12=None, y12=None, x21=None, y21=None):
    """Draw a rectangular lot and return its four corners in perimeter order."""
    if x12 is None:
        x12 = x22
    if y12 is None:
        y12 = y11
    if x21 is None:
        x21 = x11
    if y21 is None:
        y21 = y22

    corners = np.array([[x11, y11], [x12, y12], [x22, y22], [x21, y21]], dtype=float)
    error = "车位的四个角必须组成一个矩形。"
    if not np.isfinite(corners).all():
        raise ValueError(error)

    offsets = corners - corners[0]
    centered = offsets - offsets.mean(axis=0)
    angles = np.arctan2(centered[:, 1], centered[:, 0])
    order = np.argsort(angles)
    start = np.argmin(order)
    corners = corners[np.roll(order, -start)]

    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.hypot(edges[:, 0], edges[:, 1])
    if np.any(lengths == 0):
        raise ValueError(error)

    directions = edges / lengths[:, None]
    adjacent_dots = np.sum(directions * np.roll(directions, -1, axis=0), axis=1)
    if not np.allclose(adjacent_dots, 0, atol=1e-8):
        raise ValueError(error)

    outline = np.vstack((corners, corners[0]))
    plt.plot(outline[:, 0], outline[:, 1], "k-")
    return corners


def is_park(x, y, yaw, lot, id=None):
    """Check if the entire vehicle is inside or on the boundary of a park_lot."""
    corners = vehicle_corners(x, y, yaw)
    lot = np.asarray(lot, dtype=float)
    edges = np.roll(lot, -1, axis=0) - lot
    lengths = np.hypot(edges[:, 0], edges[:, 1])
    normals = np.column_stack((-edges[:, 1], edges[:, 0])) / lengths[:, None]
    offsets = corners[:, None, :] - lot
    signed_distances = np.sum(offsets * normals, axis=2)

    tolerance = 1e-8  # meters
    return bool(np.all(signed_distances >= -tolerance) or
                np.all(signed_distances <= tolerance))

def vehicle_corners(x, y, yaw):
    local = np.array([
        [LF, WIDTH / 2],
        [LF, -WIDTH / 2],
        [-LB, -WIDTH / 2],
        [-LB, WIDTH / 2]
    ])

    c = np.cos(yaw)
    s = np.sin(yaw)

    rotation = np.array([
        [c, -s],
        [s, c]
    ])

    return local @ rotation.T + np.array([x, y])


def simulate(steer, direction, total_distance=10.0):
    x, y, yaw = 0.0, 0.0, 0.0

    xs = [x]
    ys = [y]
    yaws = [yaw]

    step = 0.5
    n = int(total_distance / step)

    for _ in range(n):
        x, y, yaw = move(
            x, y, yaw,
            direction * step,
            steer
        )

        xs.append(x)
        ys.append(y)
        yaws.append(yaw)

    return np.array(xs), np.array(ys), np.array(yaws)
def simulate2(steer, direction, total_distance=10.0):
    x, y, yaw = 0.0, 0.0, 0.0

    xs = [x]
    ys = [y]
    yaws = [yaw]

    step = 0.5
    n = int(total_distance / step)

    for _ in range(100):
        x, y, yaw = move(
            x, y, yaw,
            direction * step,
            steer
        )

        xs.append(x)
        ys.append(y)
        yaws.append(yaw)

    for _ in range(100):
            x, y, yaw = move(
                x, y, 0,
                direction * step,
                steer
            )
    
            xs.append(x)
            ys.append(y)
            yaws.append(yaw)

    return np.array(xs), np.array(ys), np.array(yaws)

if __name__ == "__main__":
   
    lot = park_lot(0, 1, 10, 1, 0, 10, 10, 10)
    pose = (5, 8, np.pi / 3)
    res = is_park(*pose, lot)
    corners = vehicle_corners(*pose)
    print(f"Is the vehicle in the lot? {res}")
    plt.gca().add_patch(
                Polygon(
                    corners,
                    closed=True,
                    fill=False
                )
            )
    plt.show()

"""
 plt.figure(figsize=(10, 8))
cases = [
        (0, 1, "Straight"),
        (MAX_STEER, 1, "Forward Left"),
        (-MAX_STEER, 1, "Forward Right"),
        (MAX_STEER, -1, "Reverse Left")
    ]

    for steer, direction, name in cases:

        xs, ys, yaws = simulate(
            steer, direction
        )

        plt.plot(xs, ys, label=name)

        corners = vehicle_corners(
            xs[-1], ys[-1], yaws[-1]
        )

        plt.gca().add_patch(
            Polygon(
                corners,
                closed=True,
                fill=False
            )
        )

    


    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.title("Kinematic Bicycle Model")
    plt.xlabel("X (m)")
    plt.ylabel("Y (m)")
    plt.show()
"""
   
    


from math import cos, sin, radians
import numpy as np

center = np.array([5.0, 5.75])
angle = radians(30)
c, s = cos(angle), sin(angle)

# 车头沿车位长轴。后轴在车身中心后方 1.15 m。
rear = center - 1.15 * np.array([c, s])
corners = vehicle_corners(rear[0], rear[1], angle)

# 把四个角投影到车位的长轴和宽轴上。
dx, dy = (corners - center).T
u = c * dx + s * dy
v = -s * dx + c * dy

inside = (abs(u) <= 2.25) & (abs(v) <= 1.25)
print(inside.all())  # True
