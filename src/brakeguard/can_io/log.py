"""Writes and reads CAN logs (.blf or .asc) with python-can."""
from pathlib import Path

import can

from brakeguard.controller import Frame

TimedFrame = tuple[int, Frame]  # time in ms, frame


def write_log(path: Path, frames: list[TimedFrame]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with can.Logger(str(path)) as log:
        for t_ms, frame in frames:
            log.on_message_received(can.Message(timestamp=t_ms / 1000.0, arbitration_id=frame.can_id,
                                                data=frame.data, is_extended_id=False, channel=0))


def read_log(path: Path) -> list[TimedFrame]:
    with can.LogReader(str(path)) as log:
        return [(round(m.timestamp * 1000), Frame(m.arbitration_id, bytes(m.data))) for m in log]
