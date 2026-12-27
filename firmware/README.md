# Control unit software (STM32H753)

The braking function as a complete program for a car control unit, without an operating system.

| File | Content |
|---|---|
| `src/startup.c`, `link.ld` | First code after power-on, memory layout |
| `src/board.c` | Clock, CAN controller, timer, serial port, watchdog |
| `src/main.c` | Receive, decide every 10 ms, send, answer the tester |
| `neural/net_main.c` | A second, separate program: the radar network with recorded measurements |
| `renode/board.repl` | The simulated chip, with the right clock for the watchdog |
| `renode/CanBridge.cs` | Connects the simulated chip with the simulated car, step by step |
| `renode/CanReplay.cs` | Plays CAN messages into the simulated chip and records the answers |
| `../controller/src/` | The same decision and diagnostics code as on the PC |

```
python scripts/build_firmware.py       # build/firmware.elf
python scripts/run_virtual_ecu.py      # needs Renode 1.17, set RENODE to its path
python scripts/run_chip_in_the_loop.py # the chip brakes the simulated car, about 6 minutes
python scripts/run_network_on_chip.py  # the radar network, also needs the radar data
```

**Not tested on a real board.** The simulator accepts some settings without checking them: pin functions, the external clock and the CAN bit timing. These are written from the manual and must be checked first on real hardware. The simulator also does not tell how fast the real chip would be.
