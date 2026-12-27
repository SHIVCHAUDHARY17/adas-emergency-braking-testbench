# ADAS Emergency Braking Test Bench

[![Tests](https://github.com/SHIVCHAUDHARY17/adas-emergency-braking-testbench/actions/workflows/ci.yml/badge.svg)](https://github.com/SHIVCHAUDHARY17/adas-emergency-braking-testbench/actions/workflows/ci.yml)
![C99](https://img.shields.io/badge/C99-controller-141414)
![Python 3.11](https://img.shields.io/badge/Python-3.11%20%7C%203.12-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![CAN](https://img.shields.io/badge/CAN-DBC%20%7C%20UDS%20%7C%20XCP-ffcc00)
![License](https://img.shields.io/badge/license-MIT-1d6fb8)

**An automatic emergency brake for cars, and the test track that found its mistakes.** Radar and camera data arrive as CAN messages, a small C program decides if the car must warn or brake, and everything around it tries to prove that the decision is wrong. ADAS means driver assistance systems. Everything is software: the test bench is virtual. The brake program inside is called `brake-guard`.

![Two cars drive at 50 km/h towards a stopped car. Without emergency braking it crashes at 50 km/h, with it the car stops 6.1 m before](docs/images/with_and_without.gif)

<p align="center"><b><a href="https://shivchaudhary17.github.io/adas-emergency-braking-testbench/demo.html">Try to make it crash</a></b> &nbsp;|&nbsp; <b><a href="https://shivchaudhary17.github.io/adas-emergency-braking-testbench/tour.html">Five-minute tour</a></b> &nbsp;|&nbsp; <b><a href="https://shivchaudhary17.github.io/adas-emergency-braking-testbench/report.html">Test report</a></b> &nbsp;|&nbsp; <b><a href="https://shivchaudhary17.github.io/adas-emergency-braking-testbench/safety.html">Safety file</a></b></p>

Not drawn by hand: this is a simulation run, and the C code of this project decides when to warn and when to brake.

## The main result
I replayed 850 real driving scenes (nuScenes) and let the driver stop reacting. That gives 523 crashes. The first version prevented 409 of them. The tests showed why the others were missed, and now it is **461** (88 %, and 83 to 93 % if chance in the choice of scenes is included).

![Each mark is one crash. The number of prevented crashes grows from 0 to 409, 446 and 461 of 523](docs/images/progress.gif)

| Result | Value |
|---|---|
| Crashes prevented in replayed real traffic | 461 of 523 |
| False brakings in normal driving | 0 in 84.5 km |
| Injected sensor and message faults found | 11 of 11 |
| Decisions on the simulated chip compared with the PC | 37,934, all identical |
| Small bugs put into the C code on purpose, noticed by the tests | 1,643 of 1,689 |
| Own radar network, average precision on 150 unseen scenes | 0.66, a simple rule reaches 0.38 |

These crash and driving numbers use human labels for the other vehicles. Real sensors are clearly worse, see the limits below. All numbers come from scripts, and a test compares this page with the saved results.

## What is inside
| Field | What I built |
|---|---|
| Automotive testing | Replay of real drives with a driver who stops reacting, fault injection, an automatic search for the smallest problem that causes a crash, a closed loop of simulated chip and simulated car (virtual HiL), JUnit report |
| Embedded | C99 without memory allocation, own CAN messages (DBC), fault memory (UDS), tuning over XCP with an A2L file, watchdog, STM32H753 simulated with Renode |
| Radar, camera, AI | Radar and camera fusion, Kalman filters, own neural network for radar points in PyTorch, ported to C with 8-bit numbers |
| Robotics | The same C code as a ROS 2 node in C++ that stops a mobile robot |
| Safety | 21 requirements linked to code and tests, static check with a part of the MISRA C rules, bugs on purpose to test the tests, 8 open gaps written down |

## How it works
```mermaid
flowchart LR
  A[Real driving data] --> D
  B[Simulation] --> D
  C[Faults on purpose] --> D
  D["CAN messages<br/>checksum, counter"] --> E{{"C99 controller<br/>checks every message,<br/>then decides"}}
  E --> F[Nothing]
  E --> G[Warn]
  E --> H[Brake]
  E -. same C code .-> P[PC and browser]
  E -. same C code .-> Q[Simulated STM32]
  E -. same C code .-> R[ROS 2 robot]
  classDef key fill:#ffcc00,stroke:#141414,color:#141414
  classDef stop fill:#c8201c,stroke:#141414,color:#ffffff
  class E key
  class H stop
```
Example: at 50 km/h with a stopped car 20 m ahead, the car would have to slow down with 6.2 m/s². The limit is 6, so it brakes. More: [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md)

### The same code protects a robot
![A robot seen from above. A person steps into its way and it stops](docs/images/robot.gif)

A recorded run of the ROS 2 node with a simulated robot. The dashed circle shows where the robot would be without it.

## What it cannot do
- **Real sensors are not good enough yet.** With real radar and camera, 63 % of the labelled vehicles are found (10 scenes). A crossing car is predicted from the real radar in 20 of 30 cases, with too many false brakings.
- **No real hardware.** Never in a real car, on a real chip or on a real robot.
- **Part of the road is assumed.** 362 of the 523 crashes happen after the end of the recorded road, mostly in the first 10 m. On recorded road alone, 137 of 161 are prevented (85 %).
- **Others do not react** in the replayed drives, and I improved the function after looking at the same scenes.
- **Oncoming traffic** is not handled: 0 of 21 crashes prevented.
- **No proof of safety.** It follows ideas of ISO 26262, but no expert has reviewed it.

## Run it
The pages above are also in `docs/` (`tour.html`, `demo.html`, `report.html`, `safety.html`) and open without internet.

Needs Python 3.11 or 3.12. Nothing else: a C compiler comes with the packages.
Windows PowerShell: `.\setup.ps1` installs everything, runs the tests and opens the report.

Linux:
```
python3.11 -m venv venv
venv/bin/pip install -r requirements.txt -e .
venv/bin/pytest
venv/bin/python scripts/run_bench.py --no-real
```
There are 662 tests, none needs the dataset. How to repeat the results with real driving: [docs/REPEAT.md](docs/REPEAT.md)

## Read more
| Page | Content |
|---|---|
| [docs/RESULTS.md](docs/RESULTS.md) | All results with tables and explanations |
| [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md) | Every part in simple words |
| [docs/bugs.md](docs/bugs.md) | 24 mistakes, how they were found and what they taught me |
| [docs/decisions.md](docs/decisions.md) | Choices and reasons |
| [ROADMAP.md](ROADMAP.md) | What is done and what is open |

Driving data: nuScenes by Motional, for non-commercial use, not included. The camera network is YOLOX-s by Megvii (Apache 2.0), used without training.

License of the code: MIT. The driving data has its own terms.
