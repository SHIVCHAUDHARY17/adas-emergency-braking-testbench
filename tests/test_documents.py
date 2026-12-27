"""The documents must fit the saved results, and every file they name must exist."""
import json
import re

import numpy as np
import pytest

from brakeguard.config import PROJECT_ROOT

DOCS = PROJECT_ROOT / "docs"
README = (PROJECT_ROOT / "README.md").read_text(encoding="utf-8")
DETAILS = (DOCS / "RESULTS.md").read_text(encoding="utf-8")
EXPLANATION = (DOCS / "HOW_IT_WORKS.md").read_text(encoding="utf-8")
PAGES = [PROJECT_ROOT / "README.md", *sorted(DOCS.glob("*.md")), PROJECT_ROOT / "ROADMAP.md", PROJECT_ROOT / "CONTRIBUTING.md",
         *(PROJECT_ROOT / f / "README.md" for f in ("firmware", "fmu", "ros2"))]
MADE_LATER = ("outputs/", "build/", "venv/", "install/")  # not in the repository


def read(name):
    return json.loads((DOCS / f"{name}.json").read_text(encoding="utf-8"))


def statements() -> list[tuple[str, str]]:
    """Pieces of text that must be in a document, made from the result files."""
    results, what_if, chip, safety = read("results"), read("what_if"), read("virtual_ecu"), read("safety")
    sensors, mutation, robot = read("sensor_results"), read("mutation"), read("robot")
    history = read("history")
    real, now, people = results["real"]["all"], what_if["with crossing prediction"], what_if["with people"]
    kinds, limits = now["kinds"], {s["name"]: s["fails_at"] for s in read("crash_finder")["singles"]}
    must = [r for r in results["scenarios"] if r["kind"] == "must_avoid"]
    found, bugs = (sum(f[k] for f in mutation["files"].values()) for k in ("found", "bugs"))
    lines = [sum(c[k][i] for c in safety["coverage"].values()) for k in ("lines", "mcdc") for i in (0, 1)]
    fused, radar, camera = (sensors["methods"][m] for m in ("radar + camera", "radar only", "camera only"))
    snow = [what_if[f"snow, road {k}"]["kinds"]["all"]["avoided"] for k in ("unknown", "known")]
    blind = [r for r in sensors["blind_radar"] if r["vehicle_close_s"] is not None]
    trial, loop = read("radar_net_trial"), read("chip_in_the_loop")
    full = read("radar_net")
    alone, own = (full["whole_function"][m] for m in ("radar only", "radar + network"))
    chip_net = read("radar_net_chip")
    million = lambda name, kind: f"{chip_net['runs'][name][kind] / 1e6:.1f} million"
    worst = chip_net["runs"]["8 bits, only points that matter"]["most_instructions"]
    alone150, net150, best150 = (read("radar_only")["validation"]["methods"][m] for m in ("radar only", "radar + network", "network, no oncoming"))
    rules = read("radar_only_rules")["training"]["methods"]
    sizes, junit = read("radar_net_sizes"), (DOCS / "test_report.xml").read_text(encoding="utf-8")
    sides = read("side_radars")["parts"]
    cross = list(read("radar_junction").values())
    delay = np.median([v for r in cross for v in r["later_s"]])
    sure = read("how_sure")
    percent = lambda r: f"{100 * r[0]:.0f} to {100 * r[1]:.0f}"
    saved = sure["prevented"]
    ranges = [f"| {100 * saved[k]['prevented'] / saved[k]['crashes']:.0f} % | {percent(saved[k]['range'])} % |" for k in ("all", "ahead", "crossing")] + [
        f"come from only {saved['all']['scenes']} scenes", f"(only {saved['crossing']['scenes']} scenes)",
        f"the first range would be {percent(saved['all']['range_if_independent'])} %",
        f"| + {100 * (now['kinds']['all']['avoided'] - what_if['vehicle ahead only']['kinds']['all']['avoided']) / now['crashes_without']:.0f} points | {percent(saved['all']['better_than_without_prediction'])} points |",
        f"without junction prediction ({what_if['vehicle ahead only']['kinds']['all']['avoided']} prevented)",
        f"| {sure['network']['network']:.2f} | {sure['network']['network_range'][0]:.2f} to {sure['network']['network_range'][1]:.2f} |",
        f"| {sure['network']['network'] - sure['network']['rule']:.2f} | {sure['network']['difference_range'][0]:.2f} to {sure['network']['difference_range'][1]:.2f} |",
        f"| {sure['junction_with_radar']['predicted']} of {sure['junction_with_radar']['dangerous']} | {percent(sure['junction_with_radar']['range'])} % |",
        f"| {sure['false_brakings']['labels']['brakings']} | up to {sure['false_brakings']['labels']['per_100_km'][1]:.1f} |",
        "| {:.0f} | {:.0f} to {:.0f} |".format(*(100 * r["brakings"] / r["km"] for r in [sure["false_brakings"]["radar and network, no camera"]]),
                                               *sure["false_brakings"]["radar and network, no camera"]["per_100_km"])]
    left = read("remaining")["reasons"]
    ranges += [f"{t} | {left[r]['ahead']} | {left[r]['crossing']} | {left[r]['oncoming']} |" for r, t in (
        ("oncoming", "ignored on purpose"), ("brush", "and nothing happens"), ("late", "before the crash"),
        ("slower", "but not enough"), ("other", "until the end"))] + [
        f"brushes come from only {left['brush']['scenes']} scenes",
        f"So {sum(left[r]['ahead'] + left[r]['crossing'] for r in ('late', 'slower', 'other'))} real misses are left",
        f"Why are {sum(c[k] for c in left.values() for k in ('ahead', 'crossing', 'oncoming'))} crashes left?",
        f"Why are {kinds['all']['crashes'] - kinds['all']['avoided']} crashes left?"]
    road = read("remaining")["road"]
    recorded, crossing_there = road["recorded"], read("remaining")["crossing_on_recorded_road"]
    outside = kinds["all"]["crashes"] - recorded["crashes"]
    ranges += [f"{t} | {r['crashes']} ({r['scenes']} scenes) | {r['prevented']} ({100 * r['prevented'] / r['crashes']:.0f} %) | {percent(r['range'])} % |"
               for r, t in zip((road["recorded"], road["up to 10 m after"], road["further"]), ("recorded road", "after its end", "further away"))] + [
        f"only {crossing_there[0]} of the {kinds['crossing']['crashes']} crashes are on recorded road, and {crossing_there[1]} of them",
        f"{outside} of the {kinds['all']['crashes']} crashes happen there"]
    turning = [read("turning")[part][name] for part in ("training", "validation") for name in ("now", "follow turns")]
    for label, a, b in (("Crashes prevented", "prevented", "crashes"), ("of these oncoming", "oncoming_prevented", "oncoming"),
                        ("Braked in a run that would not have crashed", "calm_braked", "calm"),
                        ("Warnings in normal driving", "warnings", None), ("False brakings in normal driving", "false_brakings", None)):
        ranges.append(f"| {label} | " + " | ".join(f"{n[a]}" + (f" of {n[b]:,}" if b else "") for n in turning) + " |")
    learned = read("turning")["training"]
    assert read("turning")["validation"]["scenes_better"] == 0, "the text says that no validation scene got better"
    ranges.append(f"In training, {learned['scenes_better']} scenes got better and {learned['scenes_worse']} got worse")
    assert sum(n["prevented"] for n in turning[::2]) == kinds["all"]["avoided"], "run try_turning.py again"
    c_code, start = read("c_code"), read("history")
    misra = {rule: n for rule, n in c_code["kept"].items() if rule.startswith("misra")}
    ranges += [f"| First run | {start['misra_first_run']} |", f"| Now, without a reason | {c_code['open']} |",
               f"| Now, kept with a written reason | {sum(misra.values())} |",
               f"The {sum(misra.values())} that stay come from only {len(misra)} rules", f"missing brackets ({start['misra_brackets']} findings)",
               f"{misra['misra-c2012-15.5']} are about", f"and {misra['misra-c2012-12.3']} are wrong alarms"]
    front = [(README, text) for text in (
        f"That gives {now['crashes_without']} crashes.",
        f"The first version prevented {history['what_if_prevented'][0]['all']} of them",
        f"| {kinds['all']['avoided']} of {kinds['all']['crashes']} |", f"| {real['brakings']} in {real['km']:.1f} km |",
        f"| {sum(f['passed'] for f in results['faults'])} of {len(results['faults'])} |", f"| {loop['steps']:,}, all identical |",
        f"| {found:,} of {bugs:,} |", f"| {full['result']['all']['network']:.2f}, a simple rule reaches {full['result']['all']['simple_rule']:.2f} |",
        f"on {full['scenes']} unseen scenes", f"{safety['requirements']} requirements linked", f"{safety['gaps']} open gaps",
        f"{fused['found_percent']:.0f} % of the labelled vehicles", f"{kinds['oncoming']['avoided']} of {kinds['oncoming']['crashes']} crashes prevented",
        f"in {sum(r['predicted'] for r in cross)} of {sum(r['dangerous'] for r in cross)} cases")]
    pages = front + [
        (README, f"{outside} of the {kinds['all']['crashes']} crashes happen after the end"),
        (README, f"{recorded['prevented']} of {recorded['crashes']} are prevented ({100 * recorded['prevented'] / recorded['crashes']:.0f} %)"),
        ((DOCS / "bugs.md").read_text(encoding="utf-8"), f"{recorded['prevented']} of {recorded['crashes']} ({100 * recorded['prevented'] / recorded['crashes']:.0f} %) instead of {kinds['all']['avoided']} of"),
    ] + [(DETAILS, text) for text in ranges] + [
        (README, f"({100 * kinds['all']['avoided'] / kinds['all']['crashes']:.0f} %, and {percent(saved['all']['range'])} % if chance"),
        (DETAILS, f"| {sum(r['predicted'] for r in cross)} of {sum(r['dangerous'] for r in cross)} |"),
        (DETAILS, f"(median) | {delay:.1f} s |"), (DETAILS, f"| False brakings in {sum(r['km'] for r in cross):.1f} km | {sum(r['brakings'] for r in cross)} |"),
        *((DETAILS, f"| {r['moments']:,} | {100 * r['front']:.0f} % | {100 * r['side']:.0f} % | {100 * r['together']:.0f} % |")
          for n, r in sides.items() if n != "all"),
        (DETAILS, f"only {sides['contact expected']['vehicles']} vehicles were in the last line"),
        *((DETAILS, f"| {m['found_percent']:.0f} % | {m['extra_percent']:.0f} % | {m['warnings']} | {m['brakings']} |") for m in (alone150, net150)),
        (DETAILS, f"| {best150['found_percent']:.0f} % | {best150['extra_percent']:.0f} % | {best150['warnings']} | **{best150['brakings']}** |"),
        *((page, f"{rules['radar + network']['brakings']} to {rules['network, no oncoming']['brakings']}") for page in (DETAILS, EXPLANATION)),
        *((EXPLANATION, f"| {r['weights']:,} | {r['all']:.3f} |") for n, r in sizes.items() if n not in ("as now", "wider and longer")),
        (DETAILS, f"all reach between {min(r['all'] for r in sizes.values()):.2f} and {max(r['all'] for r in sizes.values()):.2f}"),
        (EXPLANATION, f"the same {sizes['as now']['training_scenes']} scenes and compared on {sizes['as now']['compared_scenes']} others"),
        (DETAILS, f"lists {re.search('tests=.([0-9]+)', junit).group(1)} test cases"),
        (DETAILS, f"{sum(r['avoided'] for r in must)} of {sum(r['runs'] for r in must)} runs"),
        (DETAILS, f"| {min(r['shortest_warn_lead_s'] for r in must):.2f} s |"),
        (DETAILS, f"| {real['brakings']} in {real['km']:.1f} km ({real['hours']:.1f} h, {real['scenes']} scenes) |"),
        (DETAILS, f"| Warnings in the same driving | {real['warnings']} |"),
        (DETAILS, f"{sum(f['passed'] for f in results['faults'])} of {len(results['faults'])}, safe mode after at most "
                 f"{max(f['mode_ms'] for f in results['faults'] if f['fault'] != 'radar blind')} ms"),
        (DETAILS, f"{now['runs']:,} such runs from {real['scenes']} scenes give {now['crashes_without']} crashes"),
        (DETAILS, f"**{kinds['all']['avoided']} ({100 * kinds['all']['avoided'] / kinds['all']['crashes']:.0f} %)**"),
        *((DETAILS, f"| {k['crashes']} | {k['situations']} | {k['avoided']} |")
          for k in (people["kinds"][n] for n in ("person", "two-wheeler", "other vehicle"))),
        (DETAILS, f"brakes in {100 * now['calm_braked'] / now['calm']:.1f} %"),
        (DETAILS, f"with {real['with_people'][0]} warnings"),
        (DETAILS, f"prevents only {snow[0]} of {kinds['all']['crashes']}"), (DETAILS, f"prevents **{snow[1]}**"),
        (DETAILS, f"there are {real['wrong_grip']['3.0'][1]} false brakings"),
        (DETAILS, f"| {limits['gap_offset_m']:.1f} m |"), (DETAILS, f"| {100 * (1 - limits['closing_scale']):.0f} % |"),
        (DETAILS, f"| {limits['latency_ms']:.0f} ms |"), (DETAILS, f"| {limits['brake_delay_ms']:.0f} ms |"),
        (DETAILS, f"| {limits['max_decel']:.1f} m/s² |"),
        (DETAILS, f"All {chip['sent']:,} CAN messages"),
        (DETAILS, f"| {sum(r['passed'] for r in loop['scenarios'])} of {len(loop['scenarios'])} passed |"),
        (DETAILS, f"| {sum(r['passed'] for r in loop['faults'])} of {len(loop['faults'])} |"),
        (DETAILS, f"({len(loop['real'])} different situations) | {sum(r['avoided'] for r in loop['real'])} crashes prevented, "
                 f"the PC version prevents the same {sum(r['avoided_pc'] and r['avoided'] for r in loop['real'])} |"),
        (DETAILS, f"| {loop['steps']:,}, all identical |" if loop["different"] == 0 else "not identical"),
        (DETAILS, f"{safety['requirements']} requirements that follow"), (DETAILS, f"{safety['gaps']} gaps that are still open"),
        (DETAILS, f"{found:,} of {bugs:,}, the other {bugs - found} are explained"),
        (DETAILS, f"{lines[2]} of {lines[3]} conditions"), (DETAILS, f"in {len(robot)} situations"),
        (DETAILS, f"({sensors['measurements']} radar measurements)"),
        *((DETAILS, f"| {m['found_percent']:.0f} % | {m['extra_percent']:.0f} % | {m['gap_error_m']:.2f} m |")
          for m in (camera, radar, fused)),
        (DETAILS, f"{sum(r['reported_s'] is not None for r in blind)} of the {len(blind)} scenes"),
        (EXPLANATION, f"| {lines[0]} of {lines[1]} |"), (EXPLANATION, f"| {lines[2]} of {lines[3]} |"),
        (EXPLANATION, f"| {found:,} of {bugs:,} |"),
        (DETAILS, f"only {trial['weights']:,} weights"),
        (DETAILS, f"| Radar only | {alone['found']} of {alone['labelled']:,} | {alone['wrong_vehicle']} | {alone['nothing']} "
                 f"| {alone['extra']} of {alone['empty']:,} |"),
        (DETAILS, f"| Radar + own network | {own['found']} | {own['wrong_vehicle']} | {own['nothing']} | {own['extra']} |"),
        (DETAILS, f"trained with {full['training_scenes']} scenes and tested with the {full['scenes']} scenes"),
        (DETAILS, f"found {trial['whole_function']['radar + network']['found']} cars"),
        *((EXPLANATION, f"| {trial['whole_function']['radar + network'][k]} | {own[k]} |") for k in ("found", "wrong_vehicle", "extra")),
        *((DETAILS, f"| {million(n, 'average_instructions')} | {million(n, 'most_instructions')} |")
          for n in ("float", "8 bits, plain C", "8 bits, special instructions", "8 bits, only points that matter")),
        *((page, f"{worst / 64e3:.0f} ms at") for page in (DETAILS, EXPLANATION)),
        *((page, f"{trial['bytes_8bit'] / 1000:.1f} KB instead of {4 * trial['weights'] / 1000:.1f} KB") for page in (DETAILS, EXPLANATION)),
        *((page, f"{100 * full['result']['all']['same_answer']:.1f} % of the points") for page in (DETAILS, EXPLANATION)),
        *((page, f"| {r['network']:.2f} | {r['simple_rule']:.2f} | {r['guessing']:.2f} |") for page in (DETAILS, EXPLANATION)
          for r in full["result"].values()),
        (DETAILS, f"{radar['labelled'] - radar['found']} of {radar['labelled']:,} labelled moments"),
    ]
    return pages


@pytest.mark.parametrize("page, text", [pytest.param(p, t, id=t[:60]) for p, t in statements()])
def test_number_in_the_text_is_the_saved_result(page, text):
    assert text in page


@pytest.mark.parametrize("page", PAGES, ids=lambda p: str(p.relative_to(PROJECT_ROOT)))
def test_named_files_exist(page):
    text = re.sub(r"```.*?```", "", page.read_text(encoding="utf-8"), flags=re.S)
    links = [t for t in re.findall(r"\]\(([^)#]+)\)", text) if "://" not in t]
    missing = [t for t in links if not (page.parent / t).exists()]
    folders = "scripts|docs|src|tests|web|can|configs|controller|firmware|safety|fmu|ros2|bench|data|tracking|perception"
    for name in re.findall(rf"`((?:{folders})/[\w./-]+\.\w+)`", text):
        places = [PROJECT_ROOT, PROJECT_ROOT / "src" / "brakeguard", page.parent]
        if not name.startswith(MADE_LATER) and not any((p / name).exists() for p in places):
            missing.append(name)
    assert missing == []


def test_number_of_tests_in_the_readme(request):
    """Only checked in a complete run without a filter."""
    session = request.session
    if session.testscollected < 400 or session.config.option.keyword or session.config.option.deselect:
        pytest.skip("not a complete run")
    assert f"{session.testscollected} tests, none needs the dataset" in README


def test_picture_shows_the_current_result():
    """If this fails: python scripts/take_pictures.py"""
    shown = json.loads((DOCS / "images" / "numbers.json").read_text(encoding="utf-8"))
    kinds = read("what_if")["with crossing prediction"]["kinds"]["all"]
    assert shown == dict(crashes=kinds["crashes"], prevented=kinds["avoided"])


def test_readme_stays_short_and_counts_the_bugs():
    """Nobody reads a long start page. Details belong into docs/RESULTS.md."""
    text = re.sub(r"```.*?```|<[^>]*>|\(http[^)]*\)", "", README, flags=re.S)  # without diagrams, commands and web addresses
    assert len(text.split()) < 900
    bugs = len(re.findall(r"^## \d+\.", (DOCS / "bugs.md").read_text(encoding="utf-8"), re.M))
    assert f"{bugs} mistakes" in README


def test_ranges_belong_to_the_current_results():
    """If this fails: python scripts/how_sure.py"""
    sure, kinds, net = read("how_sure"), read("what_if")["with crossing prediction"]["kinds"], read("radar_net")["result"]["all"]
    for kind, r in sure["prevented"].items():
        assert (r["crashes"], r["prevented"]) == (kinds[kind]["crashes"], kinds[kind]["avoided"])
    assert sure["network"]["network"] == pytest.approx(net["network"]) and sure["network"]["rule"] == pytest.approx(net["simple_rule"])
