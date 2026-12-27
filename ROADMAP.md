# Roadmap

A virtual test track for driver-assistance functions. The braking function is the first thing tested on it.

| Part | Status |
|---|---|
| C controller, CAN messages, simulation, injected faults | done |
| Real radar and camera on 10 scenes, 850 scenes with labels | done |
| What-if runs with a driver who stops reacting, junction prediction, people and two-wheelers | done |
| Crash finder: the smallest problems that cause a crash | done |
| Program on a simulated STM32H753, fault memory (UDS), tuning (XCP and A2L) | done |
| Blind radar, slippery roads | done |
| Safety file with checked links, bugs on purpose to test the tests | done |
| Robot version (ROS 2), web demo, tour page | done |
| FMU for Simulink and other tools | done, tested on Linux and Windows, not yet tried in Simulink |
| Own small neural network for radar points: data, training, C code, trial with 10 scenes | done |
| The same network trained on all 850 scenes with the official split | done, better than the trial |
| A larger network: is it worth its time on the chip? | done: no |
| The network with 8-bit whole numbers on the simulated chip | done, just fast enough at 64 MHz, needs a higher clock for some reserve |
| Closed loop with the chip: the simulated car drives, the simulated chip brakes it (virtual hardware-in-the-loop) | done |
| Test report in a standard format (JUnit XML), as test systems in companies read it | done |
| What if the camera fails: brake with radar and network? | done: no, still 2 false brakings in 15.5 km |
| Ignore oncoming vehicles in the radar and camera fusion too | done |
| The network and the closed loop on the tour page | done |
| Side radars for crossing traffic at junctions? | done: not needed in dangerous moments |
| Junction prediction with the real front radar instead of labels | done: 20 of 30 predicted, but too many false brakings to use it |
| Pictures and pages for GitHub: short start page, details in `docs/RESULTS.md` | done |
| How sure are the results? Ranges counted per scene, not per run | done |
| Why are 62 what-if crashes left? Every one sorted by its reason | done |
| Follow turning cars along their curve: great in training, no gain in validation | tested, not adopted |
| Static check of the C code with MISRA rules, reasons for everything that stays | done |
| Last check for version 1.0: fresh copy with Python 3.11 and 3.12, all pages on desktop and phone, all links | done |
| Real STM32 board: pins, clock, CAN timing, execution time | open |
| New recordings that were never used for improvements | open |

## Rules
- Every number comes from a script. Bad results are reported too.
- Failures are shown: `docs/bugs.md` for mistakes, the safety file for open gaps.
- No nuScenes data in the repository.
