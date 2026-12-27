# How to change this project

Radar and camera emergency braking with an automatic test bench. Read `README.md` and `docs/HOW_IT_WORKS.md` first.

## Rules
- Never invent a result. Every number in the documents comes from a script in this repository.
- If something fails, show the evidence and the cause, fix it, and add it to `docs/bugs.md`.
- After a change, update `docs/HOW_IT_WORKS.md` in simple English, with a small worked example.
- Write down choices in `docs/decisions.md`.
- Never commit nuScenes data or pages that contain its positions. They stay in `outputs/`.
- Do not claim ISO 26262 conformity, a real vehicle, a real board or a real robot.

## Commands
| When | Command |
|---|---|
| Always | `pytest` |
| C code or its tests changed | `python scripts/check_c_code.py` (needs cppcheck), `python scripts/test_the_tests.py` (Linux, about 13 minutes), then `python scripts/check_safety.py` |
| `aeb.c`, limits or simulation changed | also `run_bench.py`, `run_what_if.py`, `find_crashes.py`, `run_virtual_ecu.py`, `run_chip_in_the_loop.py`, `build_web.py` |
| Names, units or ranges for tuning changed | `python scripts/build_a2l.py` |
| `neural/` or `learning/` changed | `train_radar_net.py --trial`, then `evaluate_radar_net.py --trial` and `run_network_on_chip.py` (need the radar files, the last one also Renode) |
| Any result changed | `python scripts/build_tour.py`, `build_test_report.py`, and `take_pictures.py` and `make_gifs.py` if the main result changed |
| What-if runs, radar network or its driving test changed | `python scripts/how_sure.py`, `explain_crashes.py` |
| New details | into `docs/RESULTS.md`, the README stays short |

Long runs save their progress in `outputs/`. Start them again to continue.

## Limits of the computer this was made for
8 GB of memory, no large GPU. Load one scene at a time. The large nuScenes tables are read as a stream.
