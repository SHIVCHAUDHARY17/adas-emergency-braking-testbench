# The controller as an FMU

An FMU is a package that many simulation tools can load, for example Simulink, CarMaker or Dymola. This one holds the unchanged C controller (`controller/src/aeb.c`) for 64 bit Windows and Linux.

```
python scripts/build_fmu.py        # build/brakeguard.fmu
```

| Inputs | Outputs |
|---|---|
| speed, acceleration, road grip | decision: 0 none, 1 warn, 2 brake |
| gap, closing speed, target valid | brake request, time to collision |
| camera sees object, camera distance | mode and faults |
| vehicle signals, radar, camera alive | |

- All limits from `configs/controller.yaml` can be changed before the start.
- Inside, the values are packed into the same CAN messages as everywhere else, with counter and checksum, in the rhythm of the sensors. So switching `radar_alive` off really tests the timeout.
- If gap and closing speed stay exactly the same while driving, the controller reports a frozen radar. This is intended. Real sensors always have small errors.

**Tested:** the file follows the FMI 2.0 standard (checked with FMPy). On Linux it gives the same answers as the controller in all 13 simulated scenarios, at every 10 ms step.

**Tested** on Linux and Windows with `pytest tests/test_fmu.py`. **Not tested:** the FMU has not been loaded in Simulink yet.
