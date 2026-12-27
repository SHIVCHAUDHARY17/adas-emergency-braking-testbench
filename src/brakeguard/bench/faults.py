"""Faults that are injected between the sender and the controller.

Each factory returns a function(time_ms, message_name, frame) -> frames to deliver.
"""
from brakeguard.can_io.codec import CAMERA, EGO, RADAR, checksum
from brakeguard.controller import Frame


def silent(message: str, start_ms: int):
    """The sender stops completely."""
    return lambda t, name, frame: [] if name == message and t >= start_ms else [frame]


def corrupt(message: str, start_ms: int, end_ms: int = 10**9):
    """One bit flips on the wire, so the checksum no longer fits."""
    def apply(t, name, frame):
        if name != message or not start_ms <= t < end_ms:
            return [frame]
        return [Frame(frame.can_id, bytes([frame.data[0] ^ 0x04]) + frame.data[1:])]
    return apply


def repeat_old_message(message: str, start_ms: int):
    """The sender hangs and repeats its last message: valid checksum, frozen counter."""
    last = {}

    def apply(t, name, frame):
        if name != message:
            return [frame]
        if t < start_ms or "frame" not in last:
            last["frame"] = frame
        return [last["frame"]]
    return apply


def stuck_values(message: str, start_ms: int):
    """The values freeze, but counter and checksum stay correct."""
    last = {}

    def apply(t, name, frame):
        if name != message:
            return [frame]
        if t < start_ms or "values" not in last:
            last["values"] = frame.data[:6]
            return [frame]
        body = last["values"] + frame.data[6:7]
        return [Frame(frame.can_id, body + bytes([checksum(frame.can_id, body)]))]
    return apply


def always_no_target(message: str, start_ms: int):
    """The radar goes blind: correct messages that always say "no target"."""
    def apply(t, name, frame):
        if name != message or t < start_ms:
            return [frame]
        body = bytes(6) + frame.data[6:7]
        return [Frame(frame.can_id, body + bytes([checksum(frame.can_id, body)]))]
    return apply


# name, how to build it, fault text that must appear, mode that must follow (0 off, 1 warn only, 2 full)
LASTING_FAULTS = [
    ("Radar silent", lambda t: silent(RADAR, t), "radar missing", 0),
    ("Camera silent", lambda t: silent(CAMERA, t), "camera missing", 1),
    ("Vehicle signals silent", lambda t: silent(EGO, t), "vehicle signals missing", 0),
    ("Radar checksum wrong", lambda t: corrupt(RADAR, t), "wrong checksum", 0),
    ("Camera checksum wrong", lambda t: corrupt(CAMERA, t), "wrong checksum", 1),
    ("Vehicle signals checksum wrong", lambda t: corrupt(EGO, t), "wrong checksum", 0),
    ("Radar repeats old message", lambda t: repeat_old_message(RADAR, t), "wrong counter", 0),
    ("Camera repeats old message", lambda t: repeat_old_message(CAMERA, t), "wrong counter", 1),
    ("Radar values frozen, counter correct", lambda t: stuck_values(RADAR, t), "radar frozen", 0),
    ("Radar blind, but sends correct messages", lambda t: always_no_target(RADAR, t), "radar blind", 0),
    ("Vehicle signals repeat old message", lambda t: repeat_old_message(EGO, t), "wrong counter", 0),
]
