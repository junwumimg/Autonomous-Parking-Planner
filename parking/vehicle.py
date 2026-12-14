"""Rear axle reference, metres and radians. Adapted from vehicle_model_demo."""
import numpy as np

# Vehicle parameters
L = 2.8
WIDTH = 1.8
LF = 3.3
LB = 1.0
MAX_STEER = np.deg2rad(30)

def normalize_angle(yaw):
    return (yaw + np.pi) % (2 * np.pi) - np.pi


def move(x, y, yaw, distance, steer):
    """Exact constant-steer arc. Negative distance means reverse."""
    if not np.isfinite([x, y, yaw, distance, steer]).all() or abs(steer) > MAX_STEER:
        raise ValueError("Invalid state or steering outside vehicle limits")
    half = distance * np.tan(steer) / (2 * L)
    # Chord length, continuous at zero steering via normalized sinc.
    chord = distance * np.sinc(half / np.pi)
    return (x + chord * np.cos(yaw + half), y + chord * np.sin(yaw + half),
            normalize_angle(yaw + 2 * half))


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


