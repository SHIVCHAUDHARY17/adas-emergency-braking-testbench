# Repeat the results

## Without the dataset
```
python scripts/run_bench.py --no-real            # simulation and faults, report in outputs/
python scripts/find_crashes.py                   # crash finder, about 3 minutes
python scripts/check_safety.py --allow-skipped   # all links of the safety file
python scripts/build_web.py                      # docs/demo.html
python scripts/build_tour.py                     # docs/tour.html, from the saved results
python scripts/build_test_report.py              # docs/test_report.xml, from the saved results
python scripts/check_c_code.py                   # static check of the C code, needs cppcheck (sudo apt install cppcheck)
python scripts/test_the_tests.py                 # small bugs in the C code, Linux, about 13 minutes
```

## On the simulated chip
Needs [Renode](https://renode.io) 1.17. Set the variable `RENODE` to its path.
```
python scripts/run_chip_in_the_loop.py           # the chip brakes the simulated car, about 6 minutes
python scripts/run_virtual_ecu.py                # recorded messages, diagnostics, watchdog
python scripts/run_network_on_chip.py            # the radar network, needs the radar data
```

## With real driving (nuScenes, full dataset without images)
Set the place of the tables in `configs/data.yaml`.
```
python scripts/extract_scenes.py --version v1.0-trainval
python scripts/run_bench.py                      # all checks and the report
python scripts/run_what_if.py                    # 10,239 what-if runs, about 35 minutes
python scripts/explain_crashes.py                # why some crashes are left
python scripts/try_turning.py                    # an idea that was tested and not adopted, about 20 minutes
python scripts/how_sure.py                       # ranges for the main results, needs the radar network too
python scripts/build_replay.py                   # outputs/replay.html: five runs from above, contains nuScenes positions
```

## Real radar and camera (small dataset)
```
python scripts/extract_scenes.py --version v1.0-mini
python scripts/detect_vehicles.py
python scripts/evaluate_sensors.py
python scripts/make_demo.py scene-1094           # a video
```

## The radar network (radar files of the full dataset, 2.2 GB)
```
pip install -r requirements-training.txt
python scripts/prepare_radar.py --version v1.0-mini <mini archive>
python scripts/prepare_radar.py --version v1.0-trainval outputs/*blobs_radar.tgz
python scripts/train_radar_net.py                # about 11 minutes on two processor cores
python scripts/evaluate_radar_net.py             # in the whole function, 10 scenes
python scripts/drive_with_radar_only.py          # without a camera, 150 scenes
python scripts/compare_radar_nets.py             # other sizes, about 40 minutes
```

## Junctions with real radar
```
python scripts/extract_mounts.py
python scripts/look_sideways.py outputs/*blobs_radar.tgz
python scripts/prepare_moving.py outputs/*blobs_radar.tgz
python scripts/predict_from_radar.py
```

## Folders
| Folder | Content |
|---|---|
| `controller/` | C99 decision logic, diagnostics and tuning: no malloc, no files, no operating system calls |
| `firmware/` | Program for the STM32H753 microcontroller |
| `neural/` | The radar network in C99, with floats and with 8-bit numbers |
| `can/` | CAN message definition (DBC) and the description for tuning tools (A2L) |
| `src/brakeguard/` | Data reading, tracking, CAN layer, simulation, faults, learning, report |
| `ros2/` | The robot version as a ROS 2 package in C++ |
| `fmu/` | The controller as a package for Simulink and other tools |
| `safety/` | Dangers, requirements, gaps, and the explained bugs |
| `configs/` | All limits and scenarios |
| `web/` | Sources of the demo page and the tour |
| `scripts/` | Everything you can start |
| `tests/` | The tests |
| `docs/` | Explanation, bugs, decisions, results and reports |
