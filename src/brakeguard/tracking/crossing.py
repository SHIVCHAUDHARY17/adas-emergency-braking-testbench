"""Will a crossing vehicle and our car be at the same place at the same time?

The normal target search only sees vehicles that are already in our path. A car that comes
from the side at a junction gets there in the last moment. So we move both cars ahead in
time, ours along its curve and the other one straight on, and look for the first contact.
"""
import numpy as np

from brakeguard.data.geometry import FRONT_M, overlaps

LOOK_AHEAD_S = 2.5
STEP_S = 0.1
SIDEWAYS_COS = np.cos(np.radians(45))  # crossing: heading differs by 45 to 135 degrees
MIN_SPEED = 1.0                        # m/s, slower vehicles are handled as standing
MIN_WALKING_SPEED = 0.4                # m/s, the same for people


def crossing_target(speed: float, curve: float, others: np.ndarray, sizes: np.ndarray,
                    person: np.ndarray | None = None, turn: np.ndarray | None = None) -> tuple[float, int] | None:
    """Distance we can still drive before the first predicted contact, and which vehicle it is.

    others: (N, 5) forward, left, heading, forward speed, left speed, seen from our rear axle
    and measured over ground. Returns None if no contact is predicted.
    turn: how fast the others turn (rad/s). If it is given, they are moved along their curve, and oncoming
    vehicles are checked too. The braking function does not use this, see bench/turning.py.
    """
    if speed < MIN_SPEED or len(others) == 0:
        return None
    person = np.zeros(len(others), dtype=bool) if person is None else person
    pace = np.hypot(others[:, 3], others[:, 4])
    moving = pace > np.where(person, MIN_WALKING_SPEED, MIN_SPEED)
    # Cars that drive in our direction or towards us are handled elsewhere. People may walk in any
    # direction, also slowly from the side into our path.
    sideways = person | (np.abs(np.cos(others[:, 2])) < SIDEWAYS_COS)
    if turn is not None:
        sideways |= np.cos(others[:, 2]) < 0
    reach = FRONT_M + speed * LOOK_AHEAD_S + 15
    with np.errstate(invalid="ignore"):
        ahead = (others[:, 0] > 0) & (others[:, 0] < reach)
    chosen = np.flatnonzero(moving & sideways & ahead)
    if len(chosen) == 0:
        return None
    rows, box = others[chosen].copy(), sizes[chosen]
    if turn is not None:
        turning = np.nan_to_num(turn[chosen])
        turning = np.where(np.abs(turning) < 1e-3, 1e-3, turning)   # almost straight, but no division by zero
    for k in range(1, int(LOOK_AHEAD_S / STEP_S) + 1):
        t = k * STEP_S
        driven = speed * t
        heading = driven * curve
        if abs(curve) > 1e-4:
            x, y = np.sin(heading) / curve, (1 - np.cos(heading)) / curve
        else:
            x, y = driven, 0.0
        then = rows.copy()
        if turn is None:
            then[:, 0] += rows[:, 3] * t
            then[:, 1] += rows[:, 4] * t
        else:
            along, across = np.sin(turning * t) / turning, (1 - np.cos(turning * t)) / turning
            then[:, 0] += rows[:, 3] * along - rows[:, 4] * across
            then[:, 1] += rows[:, 3] * across + rows[:, 4] * along
            then[:, 2] += turning * t
        hit = np.flatnonzero(overlaps(x, y, heading, then, box))
        if len(hit):
            return driven, int(chosen[hit[0]])
    return None


def more_urgent(first: tuple | None, second: tuple | None) -> tuple | None:
    """Of two targets (gap, closing speed, ...), the one that needs harder braking."""
    def need(target):
        return -1.0 if target is None else max(target[1], 0.0) ** 2 / (2 * max(target[0] - 1.0, 0.1))
    return first if need(first) >= need(second) else second
