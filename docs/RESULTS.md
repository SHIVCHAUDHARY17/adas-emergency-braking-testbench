# Results in detail

All numbers come from scripts and are stored as JSON files in this folder. A test compares this page with them. The short version is in the [README](../README.md), the explanation in [HOW_IT_WORKS.md](HOW_IT_WORKS.md).

| Result | Value |
|---|---|
| Simulated crashes avoided (stopped or slower car, up to 60 km/h) | 140 of 140 runs |
| Shortest warning time before braking in those runs | 0.88 s |
| False brakings in real driving | 0 in 84.5 km (4.6 h, 850 scenes) |
| Warnings in the same driving | 38 |
| Injected faults found | 11 of 11, safe mode after at most 290 ms (blind radar: 540 ms) |
| False fault reports in real driving | 0 in 850 scenes |
| Small bugs put into the C code on purpose, noticed by the tests | 1,643 of 1,689, the other 46 are explained |
| Known gap | With a blind radar the function reports the fault and switches off. It cannot brake then |


## What if the driver had looked at the phone?
We take real drives, let the driver stop reacting at some moment, and let all others move as they did in reality. 10,239 such runs from 850 scenes give 523 crashes.

| Kind of crash | Crashes | First version | + junction prediction | + fixes from the crash finder |
|---|---|---|---|---|
| Vehicle ahead | 441 | 401 | 406 | 411 |
| Crossing vehicle | 61 | 8 | 40 | 50 |
| Oncoming vehicle | 21 | 0 | 0 | 0 |
| **All, prevented** | **523** | **409 (78 %)** | **446 (85 %)** | **461 (88 %)** |

The first version ignored crossing cars until they were in front of us. Now both cars are moved ahead in time to find the first contact. Normal driving still has 0 false brakings. In runs without a crash, the function brakes in 1.9 % (first version: 1.4 %).

**On which road do the crashes happen?** Often the real driver stopped behind a car at a traffic light, and the recording ends there. Our driver does not stop, so our car leaves the recorded road. From there on, the road is assumed to go straight on. That is the case for most crashes:

| Our car crashes | Crashes | Prevented | Range |
|---|---|---|---|
| on the recorded road | 161 (42 scenes) | 137 (85 %) | 75 to 92 % |
| up to 10 m after its end | 293 (61 scenes) | 271 (92 %) | 86 to 98 % |
| further away | 69 (27 scenes) | 53 (77 %) | 58 to 91 % |

A few metres straight on to the car in front is a safe guess. For crossing vehicles it matters more: only 17 of the 61 crashes are on recorded road, and 11 of them are prevented. The real driver may have wanted to turn. So the 85 % on recorded road is the stricter number.

**Why are 62 crashes left?** Each one has a reason:

| Reason | Vehicle ahead | Crossing | Oncoming |
|---|---|---|---|
| Oncoming vehicle, ignored on purpose | 0 | 0 | 21 |
| Only a brush: 30 cm further to the side, and nothing happens | 18 | 0 | 0 |
| Known less than 1 s before the crash | 1 | 7 | 0 |
| Braked, but not enough | 11 | 3 | 0 |
| Seen early, but not recognised as dangerous until the end | 0 | 1 | 0 |

The brushes come from only 5 scenes, for example a parked motorcycle at the edge of our path. The function ignores contacts under 30 cm on purpose: otherwise it could brake hard beside parked cars, and the labels are not exact to the centimetre either. So 23 real misses are left, most of them because the danger was known too late or the braking started too late. `python scripts/explain_crashes.py` makes this table.

**An idea that looked great, and was not adopted.** Many of the real misses have the same cause: somebody turns. An oncoming car turns left in front of us, or we turn left in front of it. The function assumes that other cars drive straight on, and it ignores oncoming cars. So I tried a better prediction: every car follows its curve, oncoming cars included. I compared nine versions of the rule on the 700 training scenes, chose one, and tested it **once** on the 150 validation scenes:

| | Training, now | Training, idea | Validation, now | Validation, idea |
|---|---|---|---|---|
| Crashes prevented | 358 of 412 | 379 of 412 | 103 of 111 | 103 of 111 |
| of these oncoming | 0 of 18 | 14 of 18 | 0 of 3 | 0 of 3 |
| Braked in a run that would not have crashed | 146 of 7,695 | 145 of 7,695 | 36 of 1,672 | 43 of 1,672 |
| Warnings in normal driving | 31 | 45 | 7 | 11 |
| False brakings in normal driving | 0 | 0 | 0 | 0 |

In training, 13 scenes got better and 1 got worse. In validation, no scene got better, but it warned and braked more often. Only 3 of the validation crashes are oncoming, so this does not prove that the idea is useless. But it is not proved to be useful either, and its price is visible. So the function stays as it is. `python scripts/try_turning.py` repeats the test.

**Watch it from above:** `python scripts/build_replay.py` makes `outputs/replay.html`, with five runs from real traffic: three prevented crashes and two that are not solved. The page contains nuScenes positions, so it is not part of this repository.

**People and two-wheelers.** With everybody on the road as possible targets, the same drives give 568 crashes:

| What is hit | Crashes | Different situations | Prevented |
|---|---|---|---|
| Person | 57 | 25 | 56 |
| Bicycle or motorcycle | 5 | 1 | 5 |
| Other vehicle | 506 | 120 | 450 |

There are about 194,000 labels of people in these drives, mostly beside the road. Normal driving still has 0 false brakings, with 55 warnings. The first version saved 50 of the 57 people and none of the two-wheelers; the rules were improved after looking at the missed cases.

**On snow** (3 m/s² instead of 9), the same function prevents only 146 of 523. If the car knows how slippery the road is, it brakes earlier and prevents **448**. The price: in harmless runs it brakes in 7 % instead of 2 %. And if the road value is wrong and claims snow on a dry road, there are 33 false brakings in 84.5 km of normal driving. A wrong "wet" causes none. Estimating the road grip is not part of this project.

## The crash finder
A search that looks for the smallest problems that already cause a crash (50 km/h towards a stopped car). It found two weaknesses nobody had noticed:

| How far may it go wrong before a crash? | Before | After the fixes |
|---|---|---|
| Radar reports the car too far away | 4.1 m | 5.8 m |
| Radar reports the closing speed too low | 8 % | 16 % |
| Delay of the sensor messages | 321 ms | 461 ms |
| Brakes react late | 380 ms | 520 ms |
| Least braking the road must allow | 6.4 m/s² | 5.6 m/s² |

Details in [bugs.md](bugs.md), numbers 6 and 7.

## On a (simulated) chip
The same C code also runs as a complete control unit program on an STM32H753 microcontroller, simulated with [Renode](https://renode.io): CAN controller, 10 ms cycle, watchdog, and a fault memory that a workshop tester can read and clear (UDS). All 22,370 CAN messages it sent in the tests are the same as on the PC, byte by byte. Results: `docs/virtual_ecu.json`. It has not run on a real board yet, see [firmware/README.md](../firmware/README.md).

**Closed loop (virtual hardware-in-the-loop).** Here the simulated chip really brakes the simulated car. Both take turns every 10 ms: the car sends its CAN messages, the chip decides, the car slows down, and the next messages show it.

| Test with the chip in the loop | Result |
|---|---|
| Simulated scenarios | 13 of 13 passed |
| Injected faults, noticed by the chip while driving | 11 of 11 |
| Real traffic, the driver stops reacting (30 different situations) | 25 crashes prevented, the PC version prevents the same 25 |
| Decisions of the chip, compared with the PC | 37,934, all identical |

`python scripts/run_chip_in_the_loop.py` repeats it. A HiL test in a company uses the real control unit; here the chip is simulated too.

## Measuring and tuning over CAN (XCP)
Engineers do not change source code to try another limit. They connect a tool such as CANape and change it in the running control unit. This works here too: `controller/src/xcp.c` speaks XCP on CAN, and `can/brakeguard.a2l` tells the tool all names, addresses, units and allowed ranges.

- **Measure:** 13 values, for example distance and needed deceleration, every 10 ms
- **Tune:** 16 limits, on a second page. The original values never change
- **Safe:** only after unlocking, only inside the allowed range, and only while the car stands still

Tested with two independent open-source tools (pyxcp and pya2l) on a virtual CAN bus, and on the simulated chip. Not tested with CANape itself.

## In Simulink and other tools
`python scripts/build_fmu.py` packs the same C code into an FMU, a format that Simulink, CarMaker and others can load. On Linux and on Windows, it gives the same answers as the controller in all 13 scenarios, tested with an independent tool. The import into Simulink is not tested yet, see [fmu/README.md](../fmu/README.md).

## On a robot (ROS 2)
The same C code also protects a small mobile robot. A C++ node sits between the navigation and the motors, compares a laser scanner with a depth camera, and slows down or stops the robot. Tested with real ROS 2 messages and a simulated robot in 8 situations:

| Situation at up to 1 m/s | Without the guard | With the guard |
|---|---|---|
| Wall ahead | crash | stops, 0.7 to 0.8 m left |
| Person steps in front, 1.2 m away | crash | stops, waits, drives on |
| Person steps in front, 0.3 m away | hit at 1.0 m/s | hit at 0.7 m/s |
| Wall ahead, laser scanner blind | crash | stops |
| Narrow corridor, or a curve in front of a wall | drives | drives, no false stop |

Details and limits: [ros2/README.md](../ros2/README.md).

## Test report
`docs/test_report.xml` lists 101 test cases in the JUnit format, which Jenkins, GitLab, GitHub and many company test systems can read: requirements, scenarios, faults, the chip in the closed loop, and the robot. Known gaps appear as "skipped", so nobody can overlook them.

## Safety file
**Open [safety.html](safety.html).** It lists what can go wrong, how dangerous it is, the 21 requirements that follow, which tests prove them, and 8 gaps that are still open. A script checks every link, so the page cannot become outdated without an error. It follows ideas from ISO 26262 and ISO 21448. It is a learning project: no safety expert has reviewed it, and it proves no conformity.

**Do the tests notice bugs?** A script puts one small bug at a time into the C code, for example `>` instead of `>=`, and runs the tests.

| | Bugs | Noticed before | Noticed now |
|---|---|---|---|
| Braking decision (`aeb.c`) | 377 | 72 % | 363 (96 %) |
| Fault memory (`diag.c`) | 505 | 70 % | 488 (97 %) |
| Tuning (`xcp.c`) | 810 | 90 % | 797 (98 %) |

All tests were green before, but many bugs would have stayed hidden, for example 248 of 848 when we tried it for the first time. The 46 bugs that are still missed change nothing that matters, and `safety/harmless_bugs.yaml` gives a reason for each. The tests reach every line of the C code and 155 of 156 conditions (MC/DC).

## Static check and MISRA rules
A static check reads the code without running it. Car companies expect one for C code, usually together with the MISRA C rules. `python scripts/check_c_code.py` uses the free tool cppcheck, which can check a part of these rules.

| Controller code | MISRA findings |
|---|---|
| First run | 312 |
| Now, without a reason | 0 |
| Now, kept with a written reason | 118 |

The check found no real bug. Most findings were about style, for example missing brackets or unused return values. The 118 that stay come from only 5 rules. Each has a reason in [c_rules.yaml](../safety/c_rules.yaml): 88 are about "only one return in each function", and 23 are wrong alarms of the tool.

**How do I know that this cleaning broke nothing?** For the missing brackets (140 findings), the compiler gave exactly the same machine code as before, for the PC and for the Cortex-M7. For the braking file `aeb.c`, the machine code for the PC is still the same after all changes. For the rest, all tests, the injected bugs and the simulated chip were repeated.

**An unexpected gain:** two lines had set two values at once. After I had split them, the injected bugs showed two holes in my tests. No test noticed if the memory for measuring was not freed completely, or if an old unlock request was still valid after a new connection. The code was right, but now there are tests for both.

This does not mean "follows MISRA": the tool knows only a part of the rules and is not certified.

## Real radar and camera
On the 10 scenes with sensor files, compared with the human labels (2635 radar measurements):

| Method | Labelled car found | Extra targets | Distance error | Closing speed error |
|---|---|---|---|---|
| Camera only | 34 % | 10 % | 1.73 m | - |
| Radar only | 68 % | 66 % | 0.71 m | 0.13 m/s |
| Radar + camera | 63 % | 12 % | 0.70 m | 0.13 m/s |

The radar alone reports many barriers and signs. The camera confirms what is a vehicle and removes most of them, at the cost of a few missed cars. Errors are medians. Oncoming vehicles are ignored, because they stay in their lane; before this rule, radar and camera had 16 % extra targets. The settings were chosen on the same 10 scenes. The radar alone misses 454 of 1,416 labelled moments: in 183 it sees nothing in our path, in 271 another object is nearer.

**A blind radar.** Dirt or snow can blind a radar, while it still sends correct messages: "no target". The camera shows the mistake. If it sees a vehicle up to 50 m ahead for half a second and the radar does not, the function reports a fault and switches off. With the real recordings, both sensors never disagreed for longer than 0.22 s, so there was no false report. When we delete the radar targets, the fault is found in 5 of the 8 scenes that have a close vehicle, 0.7 to 5.6 s after it is close. In the other 3 scenes a vehicle is close for less than 22 % of the time.

**An own neural network for the radar.** The camera is needed because a radar does not know what it sees. How much can the radar learn by itself? A small network (PyTorch, only 3,073 weights) looks at each radar point and its surroundings in the last four measurements, and decides: vehicle or not. The part that runs in the car is plain C.

It was trained with 694 scenes and tested with the 150 scenes of the official nuScenes validation split (3.1 million radar points that it never saw):

| Average precision, 1 is perfect | Network | Simple rule: "what moves is a vehicle" | Guessing |
|---|---|---|---|
| All points | 0.66 | 0.38 | 0.11 |
| Only things that stand still | 0.42 | 0.08 | 0.08 |

In the whole function, on the 10 scenes from above (not used for the training):

| Without camera | Car found | Wrong object | Nothing seen | Extra targets |
|---|---|---|---|---|
| Radar only | 962 of 1,416 | 271 | 183 | 779 of 1,187 |
| Radar + own network | 870 | 80 | 466 | 167 |
| For comparison: radar + camera | 896 | 182 | 338 | 138 |

The network removes most wrong and extra objects, but also some real cars. It is still weak with parked cars: they look like other metal beside the road. So a radar with this network almost reaches radar and camera together, but **the braking function does not use it yet**. A first trial with only 9 training scenes found 829 cars: more data helped.

**What if the camera fails?** Could the car then brake with radar and network alone? I tested it with real radar on the 150 validation scenes (15.5 km of normal driving, no camera):

| Real radar, no camera | Car found | Extra targets | Warnings | False brakings |
|---|---|---|---|---|
| Radar only | 75 % | 55 % | 33 | 7 |
| Radar + own network | 70 % | 7 % | 22 | 5 |
| Radar + own network, oncoming traffic ignored | 70 % | 5 % | 7 | **2** |

Much better, but 2 false brakings in 15.5 km are still far too many. So without the camera, the function keeps warning only and does not brake. The idea for the rule about oncoming traffic came from looking at the 5 false brakings on the validation scenes. It was then checked against other rules on 694 training scenes (68 km), where false brakings fell from 35 to 6. So the last line is a little less independent than the others.

**Would a larger network help?** No. Seven versions, with up to 12 times as many weights, a longer memory or a wider view, all reach between 0.78 and 0.79 in the same comparison. The limit is what one radar sees, not the size of the network.

**Would real radars see a car from the side in time?** The junction prediction was tested with human labels. So I checked all 850 scenes: how often does a real radar have at least one point on a crossing vehicle?

| Crossing vehicle is | Moments | Front radar | Side radars | Together |
|---|---|---|---|---|
| less than 10 m to the side | 23,908 | 92 % | 6 % | 93 % |
| 10 to 20 m to the side | 25,433 | 71 % | 31 % | 83 % |
| 20 to 40 m to the side | 31,884 | 27 % | 41 % | 57 % |
| **about to hit us (within 2.5 s)** | 304 | 93 % | 28 % | 94 % |

I expected that the two side radars are needed at junctions. But when it gets dangerous, the front radar alone already sees the vehicle in 93 % of the moments. The side radars help earlier, when it is not urgent yet. One point is not a safe detection, and only 30 vehicles were in the last line, so this is a first answer.

**And can the real radar predict the crash?** A radar measures speed only along its line of sight, but a crossing car moves across this line. So a tracking filter has to find the real direction from the change of the position. Result on all 850 recorded scenes, without camera and without labels:

| Junction prediction from the real front radar | Result |
|---|---|
| Dangerous crossing vehicles predicted | 20 of 30 |
| Delay compared with the human labels (median) | 0.0 s |
| False brakings in 84.5 km | 15 |

So the idea works with real data, but 15 false brakings are far too many. Most of them come from oncoming cars that pass close beside us: the measured point slides along the car, and this looks like sideways movement. The 461 prevented crashes above still use labels for crossing vehicles.

**On the simulated chip.** With 8-bit whole numbers instead of floats, the network needs 3.9 KB instead of 12.3 KB and gives the same answer for 99.1 % of the points. On one real scene (259 measurements), chip and PC agree in every bit. The surprise: 8 bits alone made it slower, not faster.

| Version | Instructions per measurement, average | At most |
|---|---|---|
| Float | 6.1 million | 8.3 million |
| 8 bits, plain C | 7.2 million | 9.9 million |
| 8 bits, with the special instructions of the chip | 5.1 million | 6.9 million |
| The same, without points far beside the road | 2.8 million | 4.7 million |

The radar measures every 77 ms. At one instruction per clock cycle, 4.7 million take 74 ms at the 64 MHz that the program uses now: just fast enough, but without any reserve for the other tasks. At 400 MHz it would be 12 ms. The simulator counts instructions, not real time, so this must be measured on a real board.

## How sure are these numbers?
523 crashes sound like a lot of evidence. But the what-if runs start every second, so one parked truck can give ten crashes that all end the same way. The 523 crashes come from only 118 scenes. So I draw whole scenes again and again (10,000 times, cluster bootstrap) and look how much the result changes. The ranges contain the true value in about 95 of 100 cases:

| Result | Measured | Range |
|---|---|---|
| Crashes prevented, all | 88 % | 83 to 93 % |
| Vehicle ahead | 93 % | 88 to 97 % |
| Crossing vehicle (only 29 scenes) | 82 % | 69 to 92 % |
| Gain from junction prediction and fixes, all | + 9 points | 5 to 13 points |
| Radar network, average precision (150 scenes) | 0.66 | 0.63 to 0.69 |
| Network better than the simple rule by | 0.28 | 0.26 to 0.31 |
| Crossing vehicles predicted by the real radar | 20 of 30 | 47 to 83 % |
| False brakings in 100 km, human labels | 0 | up to 3.5 |
| False brakings in 100 km, radar and network without camera | 13 | 2 to 47 |

If every run counted as a separate case, the first range would be 85 to 91 %. That looks better, but it is wrong. The last two lines show how little 84.5 km and 15.5 km can prove about rare events.

These ranges answer only one question: what if I had recorded other scenes of the same kind? They do not cover that I improved the function after looking at these scenes, or that other drivers would react.

"Gain" compares with today's code without junction prediction (416 prevented). `python scripts/how_sure.py` repeats the calculation, the result is in `how_sure.json`.

## The most useful bug
The first version braked wrongly 11 times in the 850 real scenes, and never in the 10 scenes of the small dataset. All 11 cases were parked or almost parked vehicles beside the road. The code combined the nearest point of a turned truck with its widest point and reported a gap of 0 m. After the geometry was corrected, 0 were left. Details: [bugs.md](bugs.md).

## Limits
- The 850 scenes use human labels for the vehicles ahead. Radar and camera together run only on the 10 small scenes, and there about four in ten labelled cars are missed. Far from good enough for a product. Radar without camera was tested on 150 more scenes.
- In what-if runs, other vehicles do not react to us, and after the recorded path the road is assumed to be straight. 362 of the 523 crashes happen there, most of them in the first 10 m. The junction prediction was designed after looking at these scenes.
- The 11 false brakings were studied in all 850 scenes, so there is no untouched test set. 0 events in 84.5 km does not prove a low rate for the road.
- nuScenes gives decoded signals. We turn them into CAN messages with our own DBC. They are not original raw messages.
- Scenarios are inspired by UN Regulation 152. This is not a compliance test.
- On slippery roads, the function needs a good estimate of the road grip from another system.
- The microcontroller is simulated. No real vehicle and no real board was used.
