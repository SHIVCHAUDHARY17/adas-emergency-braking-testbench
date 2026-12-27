"""Why are some crashes still not prevented? Sorts them by reason. It only looks at finished what-if runs."""
import numpy as np

from brakeguard.bench.what_if import MAX_DURATION_S, Outcome, Road
from brakeguard.data.geometry import overlaps
from brakeguard.data.traffic import Traffic

SHIFT_M = 0.3   # the same 30 cm that the target search ignores
LATE_S = 1.0    # seen or predicted less than this time before the crash

REASONS = {"oncoming": "Oncoming vehicle: ignored on purpose",
           "brush": "Only a brush: 30 cm further to the side and nothing happens",
           "late": "Known less than 1 s before the crash",
           "slower": "Braked, but not enough",
           "other": "Seen early, but not recognised as dangerous until the end"}


def is_brush(road: Road, traffic: Traffic, run: Outcome) -> bool:
    """Would there be no contact with this vehicle if our car drove 30 cm further left or right? run: without the function."""
    row = int(np.flatnonzero(traffic.numbers == run.vehicle)[0])
    metre, speed = road.start_metre(traffic.start + run.start_s), run.speed_kmh / 3.6
    touched = {-SHIFT_M: False, SHIFT_M: False}
    for t in np.arange(0.0, min(MAX_DURATION_S, traffic.end - run.start_s), traffic.step):
        x, y, yaw = road.at(metre + speed * t)
        other, size = traffic.at(run.start_s + t)[row:row + 1], traffic.sizes[row:row + 1]
        for side in touched:
            touched[side] |= bool(overlaps(x - side * np.sin(yaw), y + side * np.cos(yaw), yaw, other, size)[0])
    return not all(touched.values())


def metres_after_recording(road: Road, traffic: Traffic, run: Outcome) -> float:
    """How far behind the last recorded position our car is when it crashes. After it, the road is only assumed to be straight."""
    metre = road.start_metre(traffic.start + run.start_s) + run.speed_kmh / 3.6 * run.crash_s
    return max(metre - float(road.metre[-2]), 0.0)


def reason(without: Outcome, with_function: Outcome, brush: bool) -> str:
    """The first reason that fits."""
    if without.kind == "oncoming":
        return "oncoming"
    if brush:
        return "brush"
    reacted = [t for t in (with_function.warned_s, with_function.braked_s) if t is not None]
    if not reacted or with_function.crash_s - min(reacted) < LATE_S:
        return "late" if with_function.seen_s is None or with_function.crash_s - with_function.seen_s < LATE_S else "other"
    return "slower" if with_function.braked_s is not None else "other"
