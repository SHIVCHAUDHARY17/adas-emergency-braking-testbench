# How the emergency braking test bench works

Every part of the project in simple words. The best way to read it is with the code open beside it.

## 1. The idea in four sentences
A car drives towards another car. Radar gives the distance (gap) and how fast it shrinks (closing speed). From both we calculate how hard we must brake to just avoid the crash. If that is a lot, we warn; if it is almost too late, we brake.

## 2. The decision (`controller/src/aeb.c`)
Needed deceleration = closing speed² / (2 × remaining distance).

Example: closing speed 10 m/s, gap 12 m. We want to keep 1 m, and in the 0.25 s until the brakes work we travel 2.5 m. Remaining: 12 − 1 − 2.5 = 8.5 m. Needed: 100 / 17 = **5.9 m/s²**. The limit is 6, so we do not brake yet, but we warn.

- **BRAKE:** needed deceleration is at least 6 m/s² in 2 radar messages in a row, and the camera also reports a vehicle. If the warning is already active, one look is enough: the danger is already confirmed, so we do not wait for the next message.
- **WARN:** the same limit would be reached 1.1 s from now. No warning if the driver already brakes hard enough.
- **Why not only time to collision (TTC)?** TTC is gap / closing speed. At 60 km/h you need more time to stop than at 20 km/h, so one TTC limit does not fit all speeds. The needed deceleration includes the speed.

## 3. CAN messages (`can/brakeguard.dbc`)
| ID | Message | Content |
|---|---|---|
| 0x100 | EGO_MOTION | own speed, acceleration and road grip, every 20 ms |
| 0x200 | RADAR_TARGET | gap, closing speed, target valid |
| 0x210 | CAMERA_TARGET | vehicle ahead: yes or no, rough distance |
| 0x300 | AEB_STATUS | decision, mode, faults, brake request, TTC |

Two more pairs are for tools: 0x7E0/0x7E8 for the workshop (section 10) and 0x7F0/0x7F1 for tuning (section 15).

Every message has a **checksum** (finds changed bits) and a **counter** from 0 to 15 (finds a sender that hangs and repeats itself). The controller also checks the **age** (finds a silent sender).

These three protect only the transport. If the radar itself hangs, the messages can still be correct while the values are old. So there is a fourth check: while we drive, distance and speed always change a little. **Five identical radar messages in a row mean the radar is frozen**, and the function switches off. In 850 real scenes this never raised a false alarm.

**Fifth check, the blind radar.** A dirty radar can say "no target" for ever, and every message is correct. Only a second sensor can show this. **Example:** the camera sees a car 30 m ahead, the radar sees nothing. We count this time. After 500 ms the function says "radar blind" and switches off. As soon as the radar sees something again, the fault ends. The camera sometimes loses a car for a moment, so we do not start again at zero. We forget the time, but ten times slower than we collect it.

**Why 500 ms?** In 10 real scenes, camera and radar disagreed for at most 0.22 s. 500 ms is about twice that. Ten scenes are few, so a real project needs much more data for this number.

**Why not brake with the camera alone?** Its distance is wrong by 1.7 m in the middle case, and it has no direct speed. The function is honest and says "I am off".

## 4. What happens when something is missing
| Missing | Mode | Why |
|---|---|---|
| Radar (missing, frozen or blind) or own speed (missing) | OFF | Without distance or speed there is nothing to decide |
| Camera | WARN_ONLY | One sensor alone may warn, but not start a full braking |

If the camera fails *during* braking, we keep braking: the danger was already confirmed. If the radar fails, we bridge 250 ms and then release.

## 5. Real driving (`data/label_tables.py`, `data/lead_vehicle.py`)
1. The tables have over 2.5 GB of text. We read them piece by piece and keep only vehicles and our own positions.
2. Labels exist twice per second. We interpolate to the real radar times, about 13 per second.
3. We predict our path as a circle from speed and turn rate, and take the nearest vehicle outline inside it.
4. The controller gets the result as CAN messages, exactly like in simulation.

## 6. Radar on the camera image (`perception/radar_projection.py`)
Radar and camera do not measure at the same moment, up to 72 ms apart in our data. At the top speed of that scene the car moves **1.09 m** in that time. So each point goes: radar → car at *radar* time → world → car at *camera* time → camera → pixel. The world is the fixed place between the two times. On real data our pixels are the same as those of the nuScenes toolkit.

## 7. Real radar and camera together (`perception/radar_tracks.py`, `perception/fusion.py`)
1. **Group:** radar points that are close together and move alike become one object.
2. **Track:** connect objects from one measurement to the next (every 77 ms). An object counts after 3 hits and is dropped after 4 misses. This removes single wrong points.
3. **In our path?** Same circle as with the labels, but now with the car's own real speed and turn rate from the CAN bus data.
4. **Is it a vehicle?** Put the object on the image. It must be inside a vehicle box found by the camera network, at a similar distance.

**Oncoming vehicles are ignored.** They stay in their lane, and the labels follow the same rule. An object that comes towards us faster than 1 m/s over ground is no target. Important: the camera must ignore the same car. If only the radar did, the controller would see "camera: car ahead, radar: nothing" and report a blind radar. So a camera box that belongs to an oncoming radar object is removed too. Result: extra targets fell from 16 to 12 %, and no new false report.

**A detail to remember:** radar measures speed only along its line of sight. For an object at 30 degrees to the side, the real closing speed is larger, so we divide by the cosine.

**Distance from one camera:** the lower edge of a car's box touches the road. The camera is about 1.5 m high, so the angle to that point gives the distance. A small slope of the road already makes this wrong, which is why the camera error is larger (1.73 m against 0.71 m).

| | Good at | Bad at |
|---|---|---|
| Radar | distance, speed, night | knowing what the object is |
| Camera | knowing what the object is | distance, speed |

## 8. The what-if machine (`bench/what_if.py`, `tracking/crossing.py`)
**Problem:** real recordings contain almost no crashes, because real drivers brake. So how do you test a braking function with real traffic?

**Idea:** take a real drive and switch the driver off at some moment. The car keeps its speed and follows the recorded road. Everybody else moves as in reality. Now many harmless drives end in a crash, and our function must prevent it. This is called *closed-loop log replay*: our braking changes what happens next.

**How a contact is found:** two turned rectangles are apart if one of their four side directions separates them.

**What it taught us:** the first version prevented 91 % of the crashes with a car ahead, but only 8 of 61 with a crossing car. It looked only at vehicles that were already in our path.

**The fix:** move both cars ahead in time in steps of 0.1 s, up to 2.5 s. At the first contact, the driven distance is the room we have left. The C controller did not change at all: it still gets a distance and a closing speed.

**What is still missed:** oncoming cars. Reacting to every oncoming car straight ahead would cause false brakings on narrow roads.

**What I tried for turning cars (`bench/turning.py`):** move each car along its curve instead of straight on, with the turn rate of the last half second, and check oncoming cars too. In training it prevented 21 more crashes. On the validation scenes it prevented nothing more, but warned and braked more often. So it is switched off. This is what validation scenes are for: with the training numbers alone, I would have believed in it.

**People and bicycles** need other rules than cars:

| | Car | Person or bicycle |
|---|---|---|
| Coming towards us | ignored, it stays in its lane | counts if in our path |
| Direction | where the car points | where the person really walks |
| Touches our path only a little | ignored below 30 cm | counts |
| Slow movement from the side | handled as standing | predicted from 0.4 m/s |

These rules came from real misses. All 5 missed two-wheelers were one parked bicycle that we would only brush by 2 cm. One person walked along the road and slowly drifted into our path.

**Be careful with the number 56 of 57:** these are only 25 different situations, because the driver can stop reacting at several moments before the same crash.

**Seeing it:** `scripts/build_replay.py` draws some runs from above (`outputs/replay.html`). It only listens to the simulation and changes nothing. A test compares the shown run with the counted one. Two of the five runs are failures, on purpose: a car that is predicted too late, and an oncoming car.

**Would a real radar see the crossing car? (`bench/side_radars.py`)** The prediction above uses labels. nuScenes has two more radars that look exactly to the left and right. For each crossing vehicle we ask: did a radar have a point on it in the last 0.25 s? When a crash is possible within 2.5 s, the front radar sees the vehicle in 93 % of the moments, and the side radars bring only 1 point more. They are better when the vehicle is still 20 to 40 m away to the side (41 against 27 %).

**Can it also predict the crash? (`tracking/moving_objects.py`)** The difficulty: a radar measures only how fast something comes closer or goes away. A car that crosses exactly in front of us has a measured speed of about 0, although it drives 30 km/h. Its real speed is in the change of its position. An extended Kalman filter combines both: it starts with "speed across the line of sight unknown, up to 8 m/s", and after about 0.6 s the uncertainty is small enough.

- **Good:** 20 of 30 dangerous vehicles are predicted, half of them as early as with the labels.
- **Bad:** 15 false brakings in 84.5 km of normal driving.
- **Why:** when an oncoming car passes close beside us, the radar first sees its front, then its side. The measured point slides along the car. The filter takes this for sideways movement.

**What I tried:** stricter angles (loses half of the real cases), more hits, slower changes of direction, and less weight for the position (more false alarms, not fewer). Nothing gave a good balance. More tuning would only have fitted chance. A camera, or a radar with many more points per car, is the better answer.

**How sure is the result? (`bench/certainty.py`)** Runs that start one second apart in the same scene are almost the same test. So the script draws 118 scenes at random, some twice and some not at all, calculates the result, and repeats this 10,000 times. The middle 95 % of the results are the range. If a few scenes decide everything, the range gets wide. A test shows the effect: 40 scenes with 10 equal runs each are worth 40 answers, not 400.

## 9. The crash finder (`bench/crash_finder.py`)
**Idea:** do not wait for a failure, search for it. Seven things may go wrong: radar distance, radar speed, noise, delay, lost messages, road, brakes. Each gets a value from 0 (normal) to 1 (very bad).

1. **One at a time:** raise one problem until the car crashes. This gives the safety margin of each part.
2. **All together:** find the smallest combination that crashes. We use an *evolution strategy*: try 40 random combinations, keep the best 10, move the search there, repeat 30 times.

**What it found:**
- A closing speed 8 % too low already caused a crash. The filter trusted the speed too much, so the *distance* also became wrong, by 1.3 m. Now the filter doubts its distance a little at each step.
- Two lost radar messages at the wrong moment cost 0.23 s, or 3.2 m at 50 km/h. Now an active warning is enough to brake without waiting for a message.

**What the requirement test found:** after the second fix the car braked earlier, so the warning time fell to 0.79 s, below the required 0.8 s. The warning now starts 1.1 s ahead instead of 1.0 s.

## 10. The control unit (`firmware/`, `controller/src/diag.c`)
**One code, five places:** `aeb.c` runs on the PC, in the browser, on the chip, in an FMU and on a robot. Only the code around it changes. This works because it has no memory allocation, no files and no clock of its own: the time is passed in.

**What the chip does all the time:**
1. A CAN message arrives and waits in a buffer inside the CAN controller.
2. The program takes it out and gives it to `aeb.c`.
3. Every 10 ms it decides and sends the status message.
4. It tells the watchdog "I am alive".

**Watchdog:** an independent timer. If the program does not answer for 50 ms, the watchdog restarts the chip. We tested it with a program that gets stuck on purpose.

**Fault memory (UDS):** a fault that lasts 0.5 s is stored with a code and a snapshot: time, speed, distance. A workshop tester asks on ID 0x7E0, the control unit answers on 0x7E8.

| Request | Meaning |
|---|---|
| 0x19 | read stored faults |
| 0x14 | clear them |
| 0x22 | read the software version, or which session is active |
| 0x19 with 0x06 | how often a fault happened |

An answer longer than 7 bytes does not fit into one CAN message. It is split: first part, then the tester says "go on", then the rest. This is called ISO-TP. We test it with an independent tester library, so our code does not check itself.

**How do we know that the chip is right?** We play the same messages into the simulated chip and into the PC version, and compare every answer byte by byte.

**Closed loop: the chip brakes the car (`bench/chip_in_the_loop.py`).** In the test above, the chip only gets recorded messages. Its answer changes nothing. In the closed loop it does:

| Time of the chip | What happens |
|---|---|
| 104.1 ms | The car sends speed, radar and camera messages |
| 110.0 ms | The chip decides and sends its status |
| 114.1 ms | The car brakes as requested, and sends new messages |

While one side calculates, the time of the other side stands still. So nobody can run ahead. This is the idea of hardware-in-the-loop (HiL). In a company the control unit is real; here it is simulated, which is often called virtual HiL.

**Two clocks never agree.** The clock of the chip ran 0.02 ms per second faster than the test bench. After 13 s, a message at the edge of a millisecond was in 13,404 ms for one side and in 13,405 ms for the other. So the time to collision differed by 0.01 s. Now all messages arrive in the middle of a millisecond.

**What the simulation cannot show:** real speed, electrical problems, and wrong pin or clock settings.

## 11. The web demo (`web/`)
The C controller is compiled a second time, for the browser (WebAssembly). The page sends it the same eight-byte messages as on the PC. The simulation around it is written again in JavaScript, so there is a risk that both versions differ. That is why `tests/test_web.py` compares every message of 13 test runs, byte by byte.

**Slippery roads:** on ice, the function avoids no crash if it plans with a dry road. It starts braking at the same point, and the tyres cannot deliver. Tick "The car knows how slippery the road is" and it brakes earlier: the limit of 6 m/s² shrinks in the same ratio as the possible braking. On snow (3 instead of 9 m/s²) the limit is 6 × 3 / 9 = 2 m/s².

**The danger of this idea:** on a dry road, 2 m/s² is normal braking. If the road value is wrong, the car brakes for nothing: 33 times in 84.5 km. So an unknown value changes nothing, and a value above 9 is ignored.

## 12. The safety file (`safety/safety.yaml`, `bench/safety.py`)
It is a chain. Every step must lead to the next one:

**danger → safety goal → requirement → code → test → result**

**Example:**
1. Danger H1: the car brakes hard although nothing is ahead. A car behind could hit us.
2. Rating: S2 (bad), E4 (traffic behind us is normal), C3 (hard to avoid). 2 + 4 + 3 = 9, this gives level C.
3. Goal G1: never brake without a real and confirmed danger.
4. Requirement SR1: brake only after two radar messages in a row, or during a running warning.
5. Code: function `decide`. Test: `test_one_bad_radar_value_does_not_brake`.

`scripts/check_safety.py` runs all tests and stops with an error if a link is broken, for example if a test was renamed.

**Three questions about tests, from weak to strong:**

| Question | Name | Our result |
|---|---|---|
| Did a test run this line? | line coverage | 756 of 756 |
| Did every part of an `if` decide the result once? | MC/DC | 155 of 156 |
| Would a test notice a bug here? | mutation testing | 1,643 of 1,689 |

**Why the last one matters:** before, all tests were green. Still, 248 of the 848 bugs we tried at that time were not noticed. For example, the counter and the checksum of our own status message were never checked. Now they are.

**A fourth question: does the code look dangerous, even without running it?** This is called static analysis (`bench/static_check.py`). The tool cppcheck reads the C code and looks for bugs, for example reading behind the end of a memory. It also checks a part of the MISRA rules. These are rules of the car industry that forbid risky habits in C.

**One example:** `if (room <= 0) return;` has no brackets `{ }`. If somebody adds a second line later, it looks as if it belongs to the `if`, but it does not. So the brackets are now always there.

**Rules may be broken, but only with a reason.** "Only one return in each function" is such a rule. We leave a function early when an input is wrong, because deep nesting is harder to read. This is written in `safety/c_rules.yaml`. A test fails if a new finding has no reason, or if a reason is not needed any more.

**A trap:** the first count was 237 findings, but the real number was 312. The free tool gives every MISRA message the same text, and then shows only one of them in each line. With a separate text for each rule, all of them appear.

**What we must not claim:** that this is "ISO 26262 compliant" or "MISRA compliant". The ratings are our own estimate, and a real project needs reviews by independent experts.

## 13. The FMU (`fmu/`, `scripts/build_fmu.py`)
Car companies test functions in many tools: Simulink, CarMaker and others. FMI is a common standard for this. An FMU is a zip file with two things: an XML file that lists inputs and outputs, and the compiled code.

**Example of one step:** the tool writes speed 15 m/s and gap 30 m, and calls "do step, 10 ms". Our code packs the values into CAN messages, the controller decides, and the tool reads "brake request 9 m/s²".

**Why pack CAN messages inside?** Otherwise the checks for missing and wrong messages would not run, and we would test another program than the one on the chip.

**What we know:** the FMU gives the same answers as the controller, on Linux and on Windows. It was not opened in Simulink yet.

## 14. The robot version (`ros2/`)
**ROS 2 in one sentence:** many small programs (nodes) send messages to each other over named channels (topics).

Our node reads the wanted speed on `cmd_vel` and sends the safe speed on `cmd_vel_safe`. The motors listen only to the second one.

**Example:** the robot shall drive 1 m/s, and a wall is 1.2 m ahead.
1. The laser scanner gives 360 distances. We keep the points inside our path, 30 cm to each side.
2. The third nearest point counts. So one or two wrong points cannot stop the robot.
3. The C controller gets "1.2 m, closing with 1 m/s" as a CAN message. It wants 0.35 m of rest distance and loses 0.2 s until the brakes work: 1² / (2 × (1.2 − 0.35 − 0.2)) = 0.77 m/s² needed. The limit is 0.6, so it brakes.
4. The speed goes down with 1 m/s², and the turn goes down in the same ratio. So the robot stays on its path.

**Two layers:** `guard.cpp` decides and knows nothing about ROS. `guard_node.cpp` only connects the topics. So 17 tests run in milliseconds without ROS, and one more test starts the real node with a simulated robot.

**The most important difference:** in a car, "off" is safe, because a driver is there. For a robot, only standing still is safe. The same C code gives the same message "off", but the layer around it reacts differently.

## 15. Measuring and tuning (`controller/src/xcp.c`, `can/brakeguard.a2l`)
**The problem:** the brake limit is 6 m/s². An engineer sits in the test car and wants to try 5. Compiling and flashing again takes too long.

**The solution** is a common standard called XCP. The tool on the laptop reads and writes values in the running control unit over CAN. The A2L file is the dictionary: it says "brake_threshold is at address 0x1000, a number with fraction, unit m/s², allowed 3 to 8.5".

**Example, step by step:**
1. The tool connects: `FF`.
2. It asks for a seed and sends back the matching key. Now tuning is unlocked.
3. It switches to page 1 and writes 4.0 to address 0x1000. The function still uses page 0.
4. The car stops. The tool switches the function to page 1.
5. The next drive brakes at 4 m/s². One switch back to page 0, and everything is as before.

**Two pages:** page 0 is the original and can never be changed. Page 1 is for trying. So there is always a safe way back.

**Why only while standing?** A limit that changes in the middle of an emergency braking could stop it. The control unit refuses this, no matter what the tool wants.

**Measuring:** the tool chooses values, and the control unit sends them every 10 ms by itself. All values of one sample belong together. If the bus is too slow, a whole sample is left out, never half of it.

**The tool never sees real memory addresses.** It sees two small tables. A mistake in the tool cannot write into the program.

**What to say honestly:** "I have not used CANape. I built the other side of it, so I know what an A2L file is and what happens on the bus."

## 16. The radar network (`neural/`, `src/brakeguard/learning/`)
**The question:** is this radar point on a vehicle? A camera answers this by looking. Can the radar learn it alone?

**One point says little, its neighbours say more.** A car gives several points close together that move alike. A post gives one. So for each point, the network looks at all points within 2.5 m, from the last four measurements (about 0.25 s).

1. **Inputs:** position, strength of the reflection, speed over ground, and what the radar itself reports ("moving", "standing", ...). Older points are first moved to where they are now, because our car drove on and turned.
2. **Neighbours:** each neighbour goes through the same two small layers. Then we keep the largest value of each of the 32 outputs. So the order and the number of neighbours do not matter. This idea is called PointNet.
3. **Answer:** the point's own numbers and the 32 values go through two more layers. The result is one number. Above 0 means vehicle.

**Example:** our car drives 15 m/s and a post stands 20 m ahead. After 0.08 s the post is 18.8 m ahead. The old point is moved back by 1.2 m, so both lie on the same place, and the network sees "stands still".

**Size:** (15 + 1) · 32 + (32 + 1) · 32 + (13 + 32 + 1) · 32 + 32 + 1 = 3,073 weights.

**Where do the right answers come from?** From the human labels. A point inside a labelled vehicle, or up to 0.5 m beside it, is a "vehicle". Between 0.5 and 1.5 m nobody can be sure, so these points are not used.

**Same inputs everywhere:** the C code prepares the inputs for the training too. So the training cannot learn from numbers that look different in the car. A test compares the C code with a second version in Python and with PyTorch.

**From points to the target:** an object gets the average answer of its points, smoothed over time. The nearest object in our path that counts as a vehicle is the target.

**Training:** 694 scenes. **Test:** the 150 scenes of the official validation split of nuScenes. The 10 scenes on which we measure the whole function were left out of the training.

| 150 test scenes, average precision, 1 is perfect | Network | Simple rule | Guessing |
|---|---|---|---|
| All points | 0.66 | 0.38 | 0.11 |
| Only points that do not move | 0.42 | 0.08 | 0.08 |

The simple rule says: what moves is a vehicle, and strong reflections come first. Any network must beat such a rule, otherwise it is not worth its effort.

**In the whole function, without a camera (10 scenes):** wrong objects fall from 271 to 80 and extra targets from 779 to 167. But found cars fall too, from 962 to 870 of 1,416 moments. The controller does not use the network yet.

**Did more data help?** Before the large files were there, we tried it with the 10 scenes alone. Each scene was tested with a network trained on the other 9:

| The same 10 scenes | Trained on 9 scenes | Trained on 694 scenes |
|---|---|---|
| Car found | 829 | 870 |
| Wrong object | 64 | 80 |
| Extra targets | 194 | 167 |

**Is a larger network better?** (`scripts/compare_radar_nets.py`) All versions were trained with the same 280 scenes and compared on 47 others. Average precision for all points:

| Version | Weights | Result |
|---|---|---|
| Smaller | 1,025 | 0.782 |
| **As now** | **3,073** | **0.783** |
| Larger | 10,241 | 0.786 |
| Much larger | 36,865 | 0.787 |
| Longer memory (8 measurements) | 3,073 | 0.789 |
| Wider view (4 m) | 3,073 | 0.780 |

The differences are so small that they could be chance. So the small network stays. A parked car gives a few points, and so does a metal fence. No network can see a difference that is not in the data.

**Why not compare on the validation scenes?** If I try seven versions there and keep the best, I also keep a bit of luck, and the final number looks too good. So the choice uses training scenes only.

**What if the camera fails?** (`scripts/drive_with_radar_only.py`) Real radar on 150 scenes, without camera. With the network and the rule "ignore oncoming vehicles", false brakings fall from 7 to 2 in 15.5 km. That is still too many, so the controller keeps its rule: no camera, no braking, only warning. The 2 cases are slow tight curves with something standing beside the road.

**One honest detail:** the idea for this rule came from looking at the 5 false brakings on the validation scenes. Then it was compared with other rules on the 694 training scenes: 35 to 6 false brakings in 68 km. So these 2 are not a completely independent number.

**Be careful:** 6 of the 10 scenes belong to the official training part. The scenes themselves were left out, but other scenes from the same trips may be in the training. The 150 test scenes are the more honest number.

**8-bit whole numbers (`learning/whole_numbers.py`, `neural/radar_net8.c`).** A float needs 4 bytes, a small whole number 1 byte. Each group of numbers gets a step. Example: if values go up to 6.35, one step is 6.35 / 127 = 0.05, and 1.0 is stored as 20. Result: 3.9 KB instead of 12.3 KB, and 99.1 % of the points get the same answer.

**On the simulated chip (`firmware/neural/net_main.c`):** the chip calculates 259 real measurements and sends a checksum of all answers. It is the same as on the PC, every time. For this, the code must avoid everything that differs between computers: own formulas for sine and cosine, and no combined multiply-and-add for floats.

**A useful surprise:** the first 8-bit version needed more instructions than the float version (7.2 against 6.1 million). The chip has a unit for floats, but with plain C each 8-bit number must be loaded and widened one by one. The instruction SMLAD multiplies two pairs at once. With it: 5.1 million, and still the same answers.

**Calculate only what can matter.** Points more than 12 m to the side can never become a target. Leaving them out (they still help as neighbours) saves almost half: 2.8 instead of 5.1 million instructions on average.

**Fast enough?** 4.7 million instructions in the worst measurement are 74 ms at 64 MHz, if each takes one clock cycle. The radar measures every 77 ms, so there is no reserve for other tasks. At 400 MHz: 12 ms. This is an estimate. The simulator does not show waiting times for memory.
