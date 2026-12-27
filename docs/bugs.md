# Bugs

## 1. 11 false brakings beside parked vehicles
- **Symptom:** the controller braked 11 times in 850 real scenes. In the 10 mini scenes it never did.
- **How it was found:** `scripts/run_bench.py` on all scenes, then a list of position, angle and speed for each case. All 11 targets stood still or almost still beside the road, and our car passed them.
- **Cause:** for a turned vehicle, the code used its nearest point for the distance and its widest point for "is it in our path?". These are different points. For a 17 m truck in scene-0171 the reported gap was 0 m; the only part in our path was 14 m away.
- **Fix:** check points around the real outline of the vehicle and use only those inside the path. On curves, measure along the circle.
- **Result:** 11 to 0. Test: `test_long_truck_at_an_angle_beside_the_road`.
- **Tried and removed:** an extra check of the steering direction. It gave 18 instead of 22 warnings, but hid 17 % of the vehicles ahead.

## 2. Reader failed on an empty table
- **Symptom:** `ValueError` in the tests. **Cause:** the reader expected at least one record. **Fix:** return nothing for an empty table.

## 3. Frozen radar values were not detected
- **Symptom:** values froze, counter and checksum stayed correct, no fault was reported, crash at 50 km/h.
- **Cause:** checksum and counter protect the transport, not the content.
- **Fix:** five identical radar messages in a row while driving are reported as "radar frozen", and the function switches off. Not checked when standing still or without a target, because identical values are normal there.
- **Result:** found after 290 ms. No false alarm in 850 real scenes. The function does not avoid this crash, but it reports that it is off.

## 4. Too few cars found with real sensors
- **Symptom:** the first radar and camera version found 55 % of the labelled cars.
- **How it was examined:** every miss was put into a group: no radar point, no track, outside our path, or not confirmed by the camera.
- **Wrong idea:** the toolkit's filter removes "stationary candidates", so maybe stopped cars. Keeping them changed nothing.
- **What helped:** not comparing the image distance beyond 35 m (55 to 60 %), and keeping all radar states that the documentation calls valid (60 to 62 %).
- **Left:** the radar alone still misses 454 of 1,416 labelled moments. In 183 it sees nothing in our path, in 271 another object is nearer.

## 5. The web demo showed "no crash" with a dead radar
- **Symptom:** the crash map showed 3 of 240 tests without a crash, although the radar was off.
- **Cause:** the simulation stopped after 16 s. At 20 km/h and 90 m or more, the crash comes later.
- **How it was found:** a number that made no sense: without radar, nothing can be avoided.
- **Fix:** the simulation time now depends on distance and speed. Test: `test_a_late_crash_is_not_missed`.

## 6. A slightly wrong speed made the distance wrong too
- **Symptom:** the crash finder caused a crash with a closing speed only 8 % too low.
- **Cause:** the Kalman filter trusted its own prediction almost completely. With a wrong speed, the predicted distance ran 1.30 m away from the measured one.
- **Fix:** a small extra uncertainty of the distance at every step (`gap_drift_sigma`, 0.1 m). The distance error falls to 0.18 m. The price: the random error rises from 0.04 to 0.11 m (raw radar: 0.25 m).
- **Test:** `test_wrong_speed_does_not_pull_the_distance_away`.

## 7. Two lost messages cost 3 m
- **Symptom:** the crash finder caused a crash with 9 % lost messages and slightly slower brakes.
- **Cause:** the controller decided to brake only when a new radar message arrived. If two were lost at that moment, braking started 0.23 s later.
- **Fix:** during a warning, the distance moved along with time is enough.
- **Side effect:** requirement R1 failed, because earlier braking shortened the warning time to 0.79 s. `warn_lead_s` went from 1.0 to 1.1 s, and the warning time is now at least 0.88 s.
- **Result of 6 and 7 on real roads:** 461 instead of 446 of 523 what-if crashes prevented, still 0 false brakings in 84.5 km. Warnings rose from 32 to 38.

## 8. The chip did not come back after a watchdog restart
- **Symptom:** in the test with stuck software, the watchdog fired, but no message followed.
- **Cause:** in the simulator, the start address of the program is lost at a restart. A real chip keeps it. The simulator also does not set the flag "restarted by watchdog".
- **Fix:** the start address is set again after each restart (simulator script only), and the program counts its restarts in memory that survives a restart.
- **How it was found:** the first check only looked at pauses between messages. After the hang there were no more messages at all, so it reported a harmless 10 ms. The printed restart text was missing, and that showed the problem.

## 9. Slippery roads
- **Symptom:** on ice, 0 of 240 crashes were avoided in the web demo.
- **Cause:** the controller assumed that 9 m/s2 are always possible.
- **Fix:** a new signal "road grip" in the vehicle message. The brake limit shrinks in the same ratio. Unknown means: as before.
- **Result:** what-if crashes prevented on snow: 448 instead of 146 of 523.
- **New risk:** a wrong value "snow" on a dry road causes 33 false brakings in 84.5 km.

## 10. Bicycles and drifting people were missed
- **Symptom:** in the first run with people, 50 of 57 people but 0 of 5 two-wheelers were saved.
- **Cause 1:** a target had to reach 30 cm into our path. A parked bicycle that we only brush was ignored.
- **Cause 2:** only people who clearly walk sideways were predicted. One person walked along the road and slowly came into our path.
- **Fix:** for people and two-wheelers, our full width counts, and every walking direction is predicted.
- **Result:** 56 of 57 and 5 of 5. Normal driving: still 0 false brakings, warnings from 52 to 55.
- **Left:** one person comes from the side while we turn.

## 11. Green tests that would have missed 248 bugs
- **Symptom:** all tests passed, and nobody knew how good they were.
- **How it was found:** a script put 848 small bugs into the C code, one at a time. The tests noticed only 600.
- **Examples:** nothing checked the counter and the checksum of our own status message, or when exactly a timeout starts. Clearing the fault memory one place too far would have overwritten other data.
- **Fix:** tests exactly below, on and above every limit, and answers compared byte by byte. The test version of the program now stops at once if it leaves an array.
- **Result:** 815 of 848. The other 33 are explained in `safety/harmless_bugs.yaml`.
- **Also found:** the number of times a fault happened was stored, but could never be read and never went above 1. Both are fixed.
- **No mistake in the braking decision itself was found.** `aeb.c` did not change.

## 12. A blind radar was not noticed
- **Symptom:** the radar sends correct messages that always say "no target". No fault was reported, crash at 50 km/h.
- **Cause:** one sensor alone cannot show this. All checks looked at one message type only.
- **Fix:** the camera message now carries a rough distance. If the camera sees a vehicle up to 50 m ahead and the radar does not, for 0.5 s, the function reports "radar blind" and switches off.
- **How the limit was chosen:** in 10 real scenes both sensors disagreed for at most 0.22 s.
- **Result:** reported 3.0 s before the crash in the simulation. With real recordings and deleted radar targets: 5 of 8 scenes, no false report in 10.
- **Left:** the function cannot brake without the radar. And if the camera sees nothing either, nobody notices.

## 13. The robot did not wait after an emergency stop
- **Symptom:** in the ROS 2 simulation, the state changed from "emergency stop" directly to "driving", with a wall 1 m ahead.
- **Cause:** the robot waits until the way is free for 1 s. But this time was also counted before the stop, so it was already over.
- **Why the unit test missed it:** there, the robot stopped so close to the wall that the way was not free anyway.
- **Fix:** every stop starts the time again. A new test takes the wall away in the middle of the braking.
- **Second change:** the robot now needs 1.0 m instead of 0.6 m to drive on. Before, it drove on after the stop, had to stop again, and ended only 0.11 m before the wall.

## 14. Tests that asked the wrong witness
- **Symptom:** the new tests for the tuning ranges all passed. But when a script changed a range in the C code, they still passed.
- **Cause:** the tests asked the C code for its ranges, and then checked the C code with them. That can never fail.
- **Fix:** the 32 numbers are written down a second time in the test, on purpose.
- **Lesson:** the expected value must come from somewhere else than the code under test.

## 15. Two safety requirements disappeared
- **Symptom:** two new requirements were in the safety file, but the report still counted 19.
- **Cause:** they stood behind a longer text, and the file format took them as a part of this text. There was no error.
- **Fix:** right place, and the checker now compares the number of written and read entries.

## 16. The watchdog was too fast
- **Symptom:** after a program hang, the chip was silent for 38 ms. But the watchdog is set to 50 ms, so this is impossible.
- **How it was found:** by comparing the measured number with the setting. All tests were green, because they only asked for less than 100 ms.
- **Cause:** the simulator runs the watchdog clock at 56 kHz. The real chip has 32 kHz.
- **Fix:** own chip description with the right clock (`firmware/renode/board.repl`). Now 60 ms: 50 ms plus 10 ms until the first message. The new test also has a lower limit.
- **Lesson:** a result that is better than expected needs a check too.

## 17. A first test run would have deleted the real results
- **Symptom:** in a fresh copy without the dataset, `run_bench.py --no-real` replaced the saved report with one that had no real driving in it.
- **How it was found:** by following the README like a stranger, in a new folder with a new environment.
- **Fix:** without the dataset, the report goes to `outputs/`. The saved results in `docs/` stay.
- **Also found:** the README explained most misses of the sensors with "no radar point on the car". The saved results say something else: 181 of 459.
- **Fix:** `tests/test_documents.py` compares the numbers in the README with the result files, and checks that every named file exists.

## 18. 57 answers of the chip were different, and my first explanation was wrong
- **Symptom:** with the chip in the closed loop, 57 of 37,934 answers differed from the PC. Always by 0.01 s in the time to collision, and only in the longest scenario.
- **First idea:** the chip multiplies and adds in one step, with other rounding. Switching this off changed nothing.
- **How the cause was found:** all differences came after 13 s. The time of the status messages showed that the clock of the chip runs 0.02 ms per second too fast, compared with the test bench. Messages near the edge of a millisecond got another time stamp.
- **Fix:** the messages arrive in the middle of a millisecond. Now 0 of 37,934 differ.
- **Lesson:** a fix that does not help is a proof against the idea behind it.

## 19. The first idea was right, but on Windows
- **Symptom:** in the first test on Windows, one scenario of the FMU differed from the controller by 0.01 s.
- **Cause:** the compiler used the "multiply and add in one step" instruction of the laptop's processor for the controller, but not for the FMU.
- **How it was found:** the same compiler on Linux shows the same difference in the same scenario.
- **Fix:** all versions of the C code are now built with `-ffp-contract=off`. A test checks this.

## 20. The reader failed with Windows line ends
- **Symptom:** four tests failed on Windows.
- **Cause:** the reader of the large tables looks for the line end of Linux. The original nuScenes files have it, but files written on Windows do not.
- **Fix:** both are read now, and the test uses both.

## 21. A comparison that did not notice missing messages
- **Symptom:** on a very busy computer, the simulator ended some runs too early. The script still reported "0 different".
- **How it was found:** the total number of messages was smaller than in the documents.
- **Fix:** the script now stops with an error if messages are missing.

## 22. A limit that was written down, but never counted
- **Symptom:** none. The documents said "after the recorded path the road is assumed to be straight", and it sounded like a detail.
- **How it was found:** I looked at single crashes to learn why they were not prevented. In two scenes, the curve of the road was exactly 0.000 before the crash. Real roads are never that straight.
- **What it means:** 362 of 523 crashes happen after the end of the recorded road.
- **Fix:** the results are now also given for recorded road alone: 137 of 161 (85 %) instead of 461 of 523 (88 %).
- **Lesson:** a limit without a number is only half honest.

## 23. The first number of findings was too low
- **Symptom:** the static check reported 237 MISRA findings. After I had fixed some, new ones appeared in lines that I had not touched.
- **Cause:** the free tool gives every MISRA message the same text, and then shows only the first message of each line. The others were hidden.
- **Fix:** every rule now gets its own text. The real number at the beginning was 312.
- **How it was found:** a test puts a mistake into the code on purpose, and the check did not report it.
- **Also found on the way:** two holes in the tests for tuning over CAN. The injected bugs showed them after two lines had been split.
- **Lesson:** test the tool too, not only the code.

## 24. A test run changed the saved results
- **Symptom:** after a run on Windows with no failure, two saved files counted as changed.
- **Cause:** Windows and Linux calculate the same values, but they differ in the 15th digit. The files also had other line ends.
- **Fix:** saved results are rounded to nine digits after the point, and the line ends are always the same.
- **Also found:** two values in the report were old (program size and one robot test), because they were measured after the last report.
