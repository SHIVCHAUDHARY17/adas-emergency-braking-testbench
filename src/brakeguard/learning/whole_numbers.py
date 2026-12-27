"""Turns the trained network into 8-bit whole numbers for a small chip.

Example: if the values of a layer go up to 6.35, one step is 6.35 / 127 = 0.05. The value 1.0
becomes 20. Weights get their own step for each output, so a small output loses no detail.
"""
import numpy as np

from brakeguard.learning.radar_net import NEAR, OWN, USED, Shape

LARGEST = 127


def layers(weights: np.ndarray, hidden: int) -> list[tuple[np.ndarray, np.ndarray]]:
    """The flat list of weights as (weights, offsets) of the four layers."""
    result, at = [], 0
    for outputs, inputs in ((hidden, NEAR), (hidden, hidden), (hidden, OWN + hidden), (1, hidden)):
        part = weights[at:at + outputs * (inputs + 1)].reshape(outputs, inputs + 1).astype(float)
        result.append((part[:, :-1], part[:, -1]))
        at += part.size
    return result


def usual_largest(values: np.ndarray) -> np.ndarray:
    """Largest size of each input that matters: 1 in 1,000 may be larger and is cut off."""
    return np.maximum(np.quantile(np.abs(values), 0.999, axis=0), 1e-3)


def to_whole_numbers(weights: np.ndarray, own: np.ndarray, near: np.ndarray, found: np.ndarray,
                     shape: Shape = USED) -> bytes:
    """own, near, found: inputs from the training, they show how large the numbers become. Gives rn8_t as bytes."""
    (w1, b1), (w2, b2), (w3, b3), (w4, b4) = layers(weights, shape.hidden)
    there = np.arange(shape.neighbours)[None] < found[:, None]
    points = near[there].astype(float)
    a = np.maximum(points @ w1.T + b1, 0)
    b = np.maximum(a @ w2.T + b2, 0)
    around = np.zeros((len(own), shape.hidden))
    np.maximum.at(around, np.repeat(np.arange(len(own)), found), b)
    c = np.maximum(np.concatenate([own, around], axis=1) @ w3.T + b3, 0)

    near_step, own_step = usual_largest(points) / LARGEST, usual_largest(own) / LARGEST
    near_step[-8:] = own_step[-8:] = 1 / LARGEST  # the kind of the point is 0 or 1
    step = [float(np.quantile(v[v > 0], 0.999)) / LARGEST if (v > 0).any() else 1.0 for v in (a, around, c)]
    inputs = [near_step, np.full(shape.hidden, step[0]), np.concatenate([own_step, np.full(shape.hidden, step[1])]),
              np.full(shape.hidden, step[2])]

    offsets, factors, small = [], [], []
    for n, ((w, offset), per_input) in enumerate(zip(((w1, b1), (w2, b2), (w3, b3), (w4, b4)), inputs)):
        real = w * per_input
        size = np.maximum(np.abs(real).max(axis=1), np.abs(offset) / 2**24).clip(1e-12) / LARGEST
        small.append(np.round(real / size[:, None]).astype(np.int8))
        offsets.append(np.round(offset / size).astype(np.int32))
        if n < 3:
            factor = size / step[n]
            if factor.max() >= 1:
                raise ValueError("The values of a layer are too small for 8 bits")
            factors.append(np.round(factor * 2**31).astype(np.int32))
    floats = np.concatenate([1 / near_step, 1 / own_step, size]).astype("<f4")
    whole = [x.astype("<i4").tobytes() for pair in zip(offsets, factors) for x in pair]
    return b"".join([floats.tobytes(), *whole, offsets[3].astype("<i4").tobytes(), *(w.tobytes() for w in small)])
