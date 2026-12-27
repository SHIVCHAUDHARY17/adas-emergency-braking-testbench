"""Calls the neural network in C: neural/radar_net.c, or neural/radar_net8.c with 8-bit whole numbers.

Training, tests and driving all use the same C code to prepare the inputs. So the network
never sees numbers in the car that were calculated differently in the training.
"""
import ctypes
import hashlib
import subprocess
import sys
from dataclasses import dataclass

import numpy as np

from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import compiler

FOLDER = PROJECT_ROOT / "neural"
POINTS, KINDS = 125, 8
OWN, NEAR = 5 + KINDS, 7 + KINDS


@dataclass(frozen=True)
class Shape:
    """Size of the network and how much it sees. The defaults are the same as in radar_net.h."""
    hidden: int = 32
    sweeps: int = 4
    neighbours: int = 24
    radius_m: float = 2.5

    @property
    def weights(self) -> int:
        h = self.hidden
        return (NEAR + 1) * h + (h + 1) * h + (OWN + h + 1) * h + h + 1

    @property
    def sums_per_neighbour(self) -> int:
        """Multiplications for each neighbour of each point. This is most of the work."""
        return NEAR * self.hidden + self.hidden**2


USED = Shape()
HIDDEN, NEIGHBOURS, WEIGHTS = USED.hidden, USED.neighbours, USED.weights
COLUMNS = ("x", "y", "rcs", "vx", "vy", "kind")

_libraries = {}
_floats = np.ctypeslib.ndpointer(np.float32, flags="C_CONTIGUOUS")


def _load(shape: Shape) -> ctypes.CDLL:
    if shape not in _libraries:
        files = [FOLDER / n for n in ("radar_net.c", "radar_net8.c", "batch.c", "radar_net.h", "radar_net8.h")]
        sizes = [f"-DRN_HIDDEN={shape.hidden}", f"-DRN_SWEEPS={shape.sweeps}", f"-DRN_NEIGHBOURS={shape.neighbours}",
                 f"-DRN_RADIUS_M={shape.radius_m}f"]
        digest = hashlib.sha256("".join(sizes).encode() + b"".join(f.read_bytes() for f in files)).hexdigest()[:12]
        library = PROJECT_ROOT / "build" / f"radar_net_{digest}{'.dll' if sys.platform == 'win32' else '.so'}"
        if not library.exists():
            library.parent.mkdir(exist_ok=True)
            options = ["-std=c99", "-O2", "-ffp-contract=off", "-Wall", "-Wextra", "-shared", *sizes]
            options += [] if sys.platform == "win32" else ["-fPIC"]
            subprocess.run([*compiler(), *map(str, files[:3]), *options, "-o", str(library)], check=True)
        lib = ctypes.CDLL(str(library))
        lib.rn_state_size.restype = ctypes.c_uint32
        lib.rn_init.argtypes = [ctypes.c_void_p]
        lib.rn_add.argtypes = [ctypes.c_void_p, _floats, ctypes.c_uint32] + 3 * [ctypes.c_float]
        lib.rn_scores.argtypes = [ctypes.c_void_p, _floats, _floats]
        lib.rn8_scores.argtypes = [ctypes.c_void_p, ctypes.c_char_p, _floats]
        lib.rn8_whole_scores.argtypes = [ctypes.c_void_p, ctypes.c_char_p, np.ctypeslib.ndpointer(np.int32)]
        lib.rn8_size.restype = ctypes.c_uint32
        lib.rn_all_inputs.argtypes = [ctypes.c_void_p, _floats, _floats, np.ctypeslib.ndpointer(np.int64)]
        _libraries[shape] = lib
    return _libraries[shape]


class RadarNet:
    """Keeps the last measurements. Give it every measurement in the right order.

    weights: float numbers from the training, or bytes from learning/whole_numbers.py for the 8-bit version.
    """

    def __init__(self, weights: np.ndarray | bytes | None = None, shape: Shape = USED):
        self._lib, self.shape = _load(shape), shape
        self._small = isinstance(weights, bytes)
        if self._small and len(weights) != self._lib.rn8_size():
            raise ValueError(f"The 8-bit network needs {self._lib.rn8_size()} bytes of weights, not {len(weights)}")
        if weights is not None and not self._small and np.shape(weights) != (shape.weights,):
            raise ValueError(f"The network needs {shape.weights} weights, not {np.shape(weights)}")
        self._weights = weights if weights is None or self._small else np.ascontiguousarray(weights, dtype=np.float32)
        self._state = ctypes.create_string_buffer(self._lib.rn_state_size())
        self._lib.rn_init(self._state)
        self.count = 0

    def add(self, points: np.ndarray, dt_s: float, speed: float, turn_rate: float) -> None:
        """points: (N, 6), see COLUMNS."""
        points = np.ascontiguousarray(points, dtype=np.float32)
        self.count = min(len(points), POINTS)
        self._lib.rn_add(self._state, points, len(points), dt_s, speed, turn_rate)

    def inputs(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(N, OWN), (N, NEIGHBOURS, NEAR) and the number of neighbours (N,) for the newest measurement."""
        own, near = np.zeros((self.count, OWN), np.float32), np.zeros((self.count, self.shape.neighbours, NEAR), np.float32)
        found = np.zeros(self.count, np.int64)
        self._lib.rn_all_inputs(self._state, own, near, found)
        return own, near, found

    def scores(self) -> np.ndarray:
        """One number per point of the newest measurement. Above 0 means vehicle."""
        out = np.zeros(self.count, np.float32)
        (self._lib.rn8_scores if self._small else self._lib.rn_scores)(self._state, self._weights, out)
        return out

    def whole_scores(self) -> np.ndarray:
        """Only for the 8-bit version: the answers as whole numbers, exactly as the chip has them."""
        out = np.zeros(self.count, np.int32)
        self._lib.rn8_whole_scores(self._state, self._weights, out)
        return out
