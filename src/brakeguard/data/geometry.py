"""Size of our car and contact between turned boxes."""
import numpy as np

CAR_WIDTH_M, FRONT_M, REAR_M = 1.73, 3.41, 0.67   # Renault Zoe, measured from the rear axle


def overlaps(x: float, y: float, yaw: float, others: np.ndarray, sizes: np.ndarray) -> np.ndarray:
    """Does our car touch each box? Two boxes are apart if one of their four side directions separates them."""
    own_length, own_width = FRONT_M + REAR_M, CAR_WIDTH_M
    middle = np.array([x, y]) + (FRONT_M - REAR_M) / 2 * np.array([np.cos(yaw), np.sin(yaw)])
    away = others[:, :2] - middle
    turn = others[:, 2] - yaw
    c, s = np.abs(np.cos(turn)), np.abs(np.sin(turn))
    width, length = sizes[:, 0], sizes[:, 1]
    apart = np.zeros(len(others), dtype=bool)
    for angle, own, other in (
            (np.full(len(others), yaw), own_length, length * c + width * s),
            (np.full(len(others), yaw + np.pi / 2), own_width, length * s + width * c),
            (others[:, 2], own_length * c + own_width * s, length),
            (others[:, 2] + np.pi / 2, own_length * s + own_width * c, width)):
        distance = np.abs(away[:, 0] * np.cos(angle) + away[:, 1] * np.sin(angle))
        apart |= distance > (own + other) / 2
    return ~apart & np.isfinite(others[:, 0])
