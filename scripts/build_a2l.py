"""Writes can/brakeguard.a2l: names, addresses, units and ranges for tools such as CANape."""
from brakeguard.calibration import Item, limits, values
from brakeguard.config import PROJECT_ROOT

UNITS = {"": "NO_UNIT", "m/s2": "M_S2", "m/s": "M_S", "m": "M", "s": "S", "ms": "MS"}


def _characteristic(i: Item) -> str:
    layout = "WHOLE" if i.whole else "FRACTION"
    return f'''    /begin CHARACTERISTIC {i.name} "{i.text}"
      VALUE 0x{i.address:X} {layout} 0 {UNITS[i.unit]} {i.low:g} {i.high:g}
    /end CHARACTERISTIC'''


def _measurement(i: Item) -> str:
    kind = "ULONG" if i.whole else "FLOAT32_IEEE"
    return f'''    /begin MEASUREMENT {i.name} "{i.text}"
      {kind} {UNITS[i.unit]} 0 0 {i.low:.10g} {i.high:.10g}
      ECU_ADDRESS 0x{i.address:X}
    /end MEASUREMENT'''


def text() -> str:
    methods = "\n".join(f'''    /begin COMPU_METHOD {name} "{unit or 'no unit'}"
      IDENTICAL "%8.3" "{unit}"
    /end COMPU_METHOD''' for unit, name in UNITS.items())
    parts = [_characteristic(i) for i in limits()] + [_measurement(i) for i in values()]
    names = "\n".join(f"        {i.name}" for i in limits())
    measured = "\n".join(f"        {i.name}" for i in values())
    return f'''ASAP2_VERSION 1 71
/begin PROJECT brakeguard "Emergency braking with radar and camera"
  /begin MODULE brakeguard "Made by scripts/build_a2l.py. XCP on CAN: request 0x7F0, answer 0x7F1"
    /begin MOD_COMMON ""
      BYTE_ORDER MSB_LAST
    /end MOD_COMMON
    /begin MOD_PAR "Page 0 holds the original limits, page 1 the changed ones"
      /begin MEMORY_SEGMENT limits "Limits of the function" DATA FLASH INTERN 0x1000 0x40 -1 -1 -1 -1 -1
      /end MEMORY_SEGMENT
    /end MOD_PAR
{methods}
    /begin RECORD_LAYOUT FRACTION
      FNC_VALUES 1 FLOAT32_IEEE ROW_DIR DIRECT
    /end RECORD_LAYOUT
    /begin RECORD_LAYOUT WHOLE
      FNC_VALUES 1 ULONG ROW_DIR DIRECT
    /end RECORD_LAYOUT
{chr(10).join(parts)}
    /begin GROUP Limits "Can be changed while the car stands still"
      ROOT
      /begin REF_CHARACTERISTIC
{names}
      /end REF_CHARACTERISTIC
    /end GROUP
    /begin GROUP Values "Measured every 10 ms"
      ROOT
      /begin REF_MEASUREMENT
{measured}
      /end REF_MEASUREMENT
    /end GROUP
  /end MODULE
/end PROJECT
'''


def main() -> None:
    file = PROJECT_ROOT / "can" / "brakeguard.a2l"
    file.write_text(text(), encoding="utf-8")
    print(f"{file.relative_to(PROJECT_ROOT)}: {len(limits())} limits, {len(values())} measured values")


if __name__ == "__main__":
    main()
