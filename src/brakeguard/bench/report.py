"""Turns the results into one HTML file that opens in any browser without internet."""
from html import escape

STYLE = """
:root{--page:#f9f9f9;--card:#fff;--ink:#191919;--soft:#666;--grid:#e7e7e7;--axis:#c2c2c2;--s1:#257de0;--s2:#f47230;
--good:#006c10;--bad:#dc3c3d}
@media(prefers-color-scheme:dark){:root{--page:#0b0b0b;--card:#191919;--ink:#efefef;--soft:#9c9c9c;--grid:#303030;
--axis:#474747;--s1:#338ced;--s2:#e76624;--good:#53c556;--bad:#eb6263}}
*{box-sizing:border-box}body{margin:0;background:var(--page);color:var(--ink);font:16px/1.5 system-ui,sans-serif}
main{max-width:1000px;margin:0 auto;padding:32px 16px}h1{margin:0}h2{margin:40px 0 8px}p{max-width:72ch}
.soft{color:var(--soft)}.card{background:var(--card);border-radius:12px;padding:16px;margin:12px 0;overflow-x:auto}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:12px}.three{display:grid;grid-template-columns:repeat(auto-fit,minmax(290px,1fr));gap:12px}
.tiles b{display:block;font-size:30px;line-height:1.2}
table{border-collapse:collapse;width:100%}th,td{text-align:left;padding:7px 10px 7px 0;border-bottom:1px solid var(--grid)}
th{color:var(--soft);font-weight:500}td.n,th.n{text-align:right;font-variant-numeric:tabular-nums}
.pass,.fail{white-space:nowrap}.pass{color:var(--good);font-weight:600}.fail{color:var(--bad);font-weight:600}
svg{width:100%;height:auto;display:block;min-width:560px}svg text{fill:var(--soft);font:12px system-ui,sans-serif}
svg.small{min-width:0}svg text.v{fill:var(--ink)}.key{display:flex;gap:20px;margin-bottom:6px}.key i{display:inline-block;width:12px;height:12px;
border-radius:3px;margin-right:6px}
"""


def _mark(passed: bool) -> str:
    return '<span class="pass">✓ PASS</span>' if passed else '<span class="fail">✗ FAIL</span>'


def _table(head: list[str], rows: list[list], numeric: set[int] = frozenset()) -> str:
    def cells(tag, row):
        return "".join(f'<{tag}{" class=n" if i in numeric else ""}>{c}</{tag}>' for i, c in enumerate(row))
    return f"<table><tr>{cells('th', head)}</tr>" + "".join(f"<tr>{cells('td', r)}</tr>" for r in rows) + "</table>"


def _key(items: list[tuple[str, str]]) -> str:
    return '<div class="key">' + "".join(
        f'<span><i style="background:var({c})"></i>{escape(t)}</span>' for t, c in items) + "</div>"


def _impact_chart(rows: list[dict]) -> str:
    """Two bars per scenario: collision speed without and with the function."""
    left, width, step, bar = 285, 940, 46, 14
    top = max(r["impact_without_kmh"] for r in rows)
    scale = (width - left - 60) / top
    parts = []
    for tick in range(0, int(top) + 1, 10):
        x = left + tick * scale
        parts.append(f'<line x1="{x}" x2="{x}" y1="0" y2="{len(rows) * step}" stroke="var(--grid)"/>'
                     f'<text x="{x}" y="{len(rows) * step + 18}" text-anchor="middle">{tick}</text>')
    for i, r in enumerate(rows):
        y = i * step + 7
        parts.append(f'<text class="v" x="{left - 10}" y="{y + 19}" text-anchor="end">{escape(r["name"])}</text>')
        for k, (value, colour, label) in enumerate([(r["impact_without_kmh"], "--s2", "without"),
                                                    (r["worst_impact_kmh"], "--s1", "with, worst run")]):
            w, by = value * scale, y + k * (bar + 2)
            if value > 0:
                parts.append(f'<path d="M{left},{by}h{w - 4:.1f}q4,0 4,4v{bar - 8}q0,4 -4,4h-{w - 4:.1f}z" '
                             f'fill="var({colour})"><title>{escape(r["name"])}, {label}: {value:.0f} km/h</title></path>')
            text = f"{value:.0f}" if value > 0 else "0, no crash"
            parts.append(f'<text class="v" x="{left + w + 6:.1f}" y="{by + 11}">{text}</text>')
    parts.append(f'<line x1="{left}" x2="{left}" y1="0" y2="{len(rows) * step}" stroke="var(--axis)"/>')
    return (f'<svg viewBox="0 0 {width} {len(rows) * step + 40}" role="img" aria-label="Collision speed per scenario">'
            + "".join(parts) + f'<text x="{width - 60}" y="{len(rows) * step + 36}" text-anchor="end">'
                               "Collision speed in km/h</text></svg>")


def _speed_chart(with_trace: list, without_trace: list, warn_s: float, brake_s: float) -> str:
    width, height, left, bottom = 940, 260, 46, 30
    end = max(with_trace[-1][0], without_trace[-1][0]) + 0.3
    begin = max(0.0, warn_s - 2.0)
    top = 60
    def x(t): return left + (t - begin) / (end - begin) * (width - left - 130)
    def y(v): return 10 + (1 - v / top) * (height - bottom - 10)
    parts = [f'<line x1="{left}" x2="{x(end)}" y1="{y(v)}" y2="{y(v)}" stroke="var(--grid)"/>'
             f'<text x="{left - 8}" y="{y(v) + 4}" text-anchor="end">{v}</text>' for v in (0, 20, 40, 60)]
    parts += [f'<text x="{x(t)}" y="{height - 8}" text-anchor="middle">{t} s</text>'
              for t in range(int(begin) + 1, int(end) + 1)]
    for t, name, anchor in ((warn_s, "Warning", "end"), (brake_s, "Braking starts", "start")):
        shift = -6 if anchor == "end" else 6
        parts.append(f'<line x1="{x(t)}" x2="{x(t)}" y1="10" y2="{height - bottom}" stroke="var(--soft)" '
                     f'stroke-width="1.5" stroke-dasharray="6 4"/>'
                     f'<text class="v" x="{x(t) + shift}" y="{y(8)}" text-anchor="{anchor}">{name} {t:.2f} s</text>')
    for trace, colour, name in ((without_trace, "--s2", "Crash at 50 km/h"), (with_trace, "--s1", "Stops in time")):
        shown = [p for p in trace if p[0] >= begin]
        line = " ".join(f"{x(p[0]):.1f},{y(p[2]):.1f}" for p in shown)
        parts.append(f'<polyline points="{line}" fill="none" stroke="var({colour})" stroke-width="2" '
                     f'stroke-linejoin="round" stroke-linecap="round"/>')
        last = shown[-1]
        parts.append(f'<circle cx="{x(last[0]):.1f}" cy="{y(last[2]):.1f}" r="5" fill="var({colour})" '
                     f'stroke="var(--card)" stroke-width="2"/>'
                     f'<text class="v" x="{x(last[0]) + 10:.1f}" y="{y(last[2]) + 4:.1f}">{name}</text>')
        parts += [f'<circle cx="{x(p[0]):.1f}" cy="{y(p[2]):.1f}" r="9" fill="transparent">'
                  f"<title>{p[0]:.2f} s: {p[2]:.0f} km/h, {max(p[1], 0):.1f} m to the car ahead</title></circle>"
                  for p in shown[::2]]
    return (f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="Speed over time">' + "".join(parts) + "</svg>")


def _columns(points: list[tuple[str, float]], chosen: str, unit: str) -> str:
    width, height, bottom = 340, 190, 44
    top = max(v for _, v in points) or 1
    slot = (width - 40) / len(points)
    parts = [f'<line x1="20" x2="{width - 20}" y1="{height - bottom}" y2="{height - bottom}" stroke="var(--axis)"/>']
    for i, (label, value) in enumerate(points):
        h, cx = value / top * (height - bottom - 30), 20 + slot * (i + 0.5)
        if value > 0:
            h = max(h, 5)
            parts.append(f'<path d="M{cx - 12},{height - bottom}v-{h - 4:.1f}q0,-4 4,-4h16q4,0 4,4v{h - 4:.1f}z" '
                         f'fill="var(--s1)"><title>Limit {label} m/s²: {value:.0f} {unit}</title></path>')
        parts.append(f'<text class="v" x="{cx}" y="{height - bottom - h - 6:.1f}" text-anchor="middle">{value:.0f}</text>'
                     f'<text x="{cx}" y="{height - 26}" text-anchor="middle">{label}</text>')
        if label == chosen:
            parts.append(f'<text class="v" x="{cx}" y="{height - 8}" text-anchor="middle">chosen</text>')
    return f'<svg class="small" viewBox="0 0 {width} {height}" role="img">' + "".join(parts) + "</svg>"


def _what_if_section(data: dict) -> str:
    versions = [(n, v) for n, v in data.items() if "ahead" in v["kinds"]]
    first = versions[0][1]
    rows = [[{"all": "<b>All crashes</b>", "ahead": "Vehicle ahead, same direction or standing",
              "crossing": "Crossing vehicle", "oncoming": "Oncoming vehicle"}[kind], first["kinds"][kind]["crashes"]]
            + [f"{v['kinds'][kind]['avoided']} ({100 * v['kinds'][kind]['avoided'] / v['kinds'][kind]['crashes']:.0f} %)"
               for _, v in versions] for kind in ("all", "ahead", "crossing", "oncoming")]
    calm = [f"{v['calm_braked']} of {v['calm']}" for _, v in versions]
    return ("<h2>What if the driver had looked at the phone?</h2><p>We take real drives and choose a moment. From then "
            "on, the driver holds the speed and never brakes, while all others move as they did in reality. "
            f"{first['runs']} such runs from 850 scenes give {first['crashes_without']} crashes without the function, "
            f"in {first['situations']} different situations.</p><div class=card>"
            + _table(["Kind of crash", "Crashes"] + [f"Prevented: {n}" for n, _ in versions], rows, set(range(1, len(versions) + 2)))
            + "</div><p>In runs without a crash, the function braked anyway in " + ", ".join(calm)
            + " runs (same order as in the table). Other vehicles do not react to us, vehicle positions come from labels, and after the end of the "
            "recorded path the road is assumed to be straight. The junction prediction was designed after looking at "
            "these scenes.</p>" + (_people(data["with people"]) if "with people" in data else ""))


def _people(version: dict) -> str:
    rows = [[{"person": "Person", "two-wheeler": "Bicycle or motorcycle", "other vehicle": "Other vehicle"}[k],
             v["crashes"], v["situations"], f"{v['avoided']} ({100 * v['avoided'] / v['crashes']:.0f} %)"]
            for k, v in version["kinds"].items() if k != "all"]
    return ("<h3>With people and two-wheelers</h3><div class=card>"
            + _table(["What is hit", "Crashes", "Different situations", "Prevented"], rows, {1, 2, 3})
            + f"</div><p>One situation counts several times, because the driver can stop reacting at different moments. "
            f"In runs without a crash, the function braked in {version['calm_braked']} of {version['calm']}. "
            "The rules for people were improved after looking at the missed cases.</p>")


def _chip_section(data: dict) -> str:
    rows = [[escape(r["name"]), r["received"], r["sent"], r["different"]] for r in data["runs"]]
    return ("<h2>On a simulated chip</h2><p>The same C code as a complete program for an STM32H753 microcontroller, "
            f"simulated with Renode. The program needs {data['program_bytes'] / 1024:.1f} KB. "
            f"<b>{data['sent']} messages sent by the chip, {data['different']} different from the PC.</b> "
            f"In a test with stuck software, the watchdog restarted the chip after {data['watchdog']['longest_silence_ms']:.0f} "
            "ms of silence. No real board was used.</p><div class=card>"
            + _table(["Test", "Messages received", "Messages sent", "Different"], rows, {1, 2, 3}) + "</div>")


def _finder_section(data: dict) -> str:
    def amount(value, unit):
        return f"{100 * value:.0f} %" if unit in ("", "x") else f"{value:.{0 if unit == 'ms' else 1}f} {unit}"
    rows = [[escape(s["text"]), amount(s["normal"], s["unit"]),
             "no crash found" if s["fails_at"] is None else amount(s["fails_at"], s["unit"])] for s in data["singles"]]
    c = data["combinations"][0]
    units = {s["name"]: s for s in data["singles"]}
    small = ", ".join(f"{escape(units[k]['text'].replace(', factor', '')).lower()}: {amount(v, units[k]['unit'])}"
                      for k, v in c["values"].items() if abs(v - units[k]["normal"]) > 0.02 * max(abs(units[k]["normal"]), 1))
    return ("<h2>Crash finder</h2><p>An automatic search for the smallest problem that makes the function fail, with "
            f"{data['runs']} simulated runs of: {escape(data['base'])}. One problem at a time:</p><div class=card>"
            + _table(["What goes wrong", "Normal", "Crash from"], rows, {1, 2}) + "</div><p><b>Smallest combination found:</b> "
            f"{small}. Together they cause a crash at {c['impact_kmh']:.0f} km/h.</p>")


def _robot_section(rows: list[dict]) -> str:
    expected = {"stop": "stop", "drive": "drive on", "go on": "stop, then drive on", "slower": "hit slower (cannot be avoided)"}

    def outcome(r):
        if r["crash"]:
            return f"hit at {r['impact_speed']:.2f} m/s"
        return f"closest {r['closest_m']:.2f} m"
    return ("<h2>The same code on a robot (ROS 2)</h2><p>The guard sits between the navigation and the motors of a small robot. "
            "It uses the same C controller, with limits for slow indoor driving. The robot and its sensors are simulated; the "
            "messages, the node and the timing are real ROS 2.</p><div class=card>" + _table(
                ["Situation", "Expected", "Without the guard", "With the guard", "Result"],
                [[escape(r["text"]), expected[r["expect"]],
                  f"crash at {r['impact_without']:.2f} m/s" if r["crash_without"] else "no crash", outcome(r), _mark(r["passed"])]
                 for r in rows]) + "</div>")


def _blind_table(rows: list[dict]) -> str:
    driven = [r for r in rows if r["vehicle_close_s"] is not None]
    found = [r for r in driven if r["reported_s"] is not None]
    return (f"<h3>What if the real radar goes blind?</h3><p>We delete all radar targets, but keep the messages and the real camera. "
            f"In {len(driven)} scenes we drive with a vehicle less than 50 m ahead. The blind radar is reported in {len(found)} of them. "
            f"With the healthy radar there is {sum(r['false_report'] for r in rows)} false report in {len(rows)} scenes. "
            f"The longest natural disagreement of both sensors is {max(r['longest_disagreement_s'] for r in rows):.2f} s; "
            "the limit is 0.5 s.</p><div class=card>" + _table(
                ["Scene", "Time with a close vehicle", "First close vehicle (s)", "Reported (s)"],
                [[r["scene"], f"{100 * r['close_share']:.0f} %", f"{r['vehicle_close_s']:.1f}",
                  "–" if r["reported_s"] is None else f"{r['reported_s']:.1f}"] for r in driven], {1, 2, 3}) + "</div>")


def _sensor_section(sensors: dict) -> str:
    def number(value, digits=2):
        return "–" if value is None else f"{value:.{digits}f}"
    rows, ranges = [], []
    for name, m in sensors["methods"].items():
        events = sensors["events"].get(name)
        count = (lambda d: "–" if events is None else sum(e["decision"] == d for e in events))
        rows.append([name, f"{m['found_percent']:.0f} %", f"{m['extra_percent']:.0f} %", number(m["gap_error_m"]),
                     number(m["closing_error_ms"]), count("WARN"), count("BRAKE")])
        ranges.append([name] + [f"{r['found_percent']:.0f} %" for r in m["ranges"]])
    heads = [r["range"] for r in next(iter(sensors["methods"].values()))["ranges"]]
    return ("<h2>Real radar and camera</h2><p>The 10 small scenes with sensor files, "
            f"{sensors['measurements']} radar measurements, compared with the human labels. "
            "<b>Found</b>: the labelled vehicle ahead was measured at the right distance. "
            "<b>Extra</b>: a target was reported although no vehicle was labelled in our path, "
            "for example a barrier.</p><div class=card>" + _table(
                ["Method", "Found", "Extra", "Distance error (m)", "Speed error (m/s)", "Warnings", "Brakings"],
                rows, {1, 2, 3, 4, 5, 6}) + "</div><p>Found, by distance:</p><div class=card>"
            + _table(["Method"] + heads, ranges, {1, 2, 3}) + "</div><p>Errors are medians. The settings were chosen "
            "on the same 10 scenes, so other scenes may give worse numbers. The controller does not yet get enough "
            "real targets to rely on: about four in ten labelled vehicles are missed.</p>" + _blind_table(sensors["blind_radar"]))


def build(results: dict) -> str:
    scenarios, real = results["scenarios"], results["real"]
    risky = [r for r in scenarios if r["kind"] != "must_ignore"]
    parts = [f"<h1>ADAS Emergency Braking Test Bench: test report</h1><p class=soft>Created {results['created']} with one command: "
             "<code>python scripts/run_bench.py</code></p>"]

    tiles = [(f"{sum(r['passed'] for r in results['requirements'])} of {len(results['requirements'])}",
              "requirements passed")]
    if real:
        tiles += [(f"{real['all']['km']:.1f} km", f"real driving replayed ({real['all']['hours']:.1f} h, "
                                                  f"{real['all']['scenes']} scenes)"),
                  (str(real["all"]["brakings"]), "false brakings in real driving"),
                  (str(real["all"]["warnings"]), "warnings in real driving")]
    parts.append('<div class="tiles">' + "".join(
        f'<div class="card"><b>{a}</b>{escape(b)}</div>' for a, b in tiles) + "</div>")

    parts.append("<h2>Requirements</h2><div class=card>" + _table(
        ["ID", "Requirement", "Measured", "Result"],
        [[r["id"], escape(r["text"]), escape(r["measured"]), _mark(r["passed"])] for r in results["requirements"]])
        + "</div>")

    example = results["example"]
    parts.append("<h2>One example: 50 km/h towards a stopped car</h2><p>Speed of our car in km/h.</p><div class=card>"
                 + _key([("Without the function", "--s2"), ("With the function", "--s1")])
                 + _speed_chart(example["with"], example["without"], example["warn_s"], example["brake_s"]) + "</div>")

    parts.append("<h2>Simulated scenarios</h2><p>Each scenario runs "
                 f"{scenarios[0]['runs']} times with different random sensor errors. The worst run is shown.</p>"
                 "<div class=card>" + _key([("Without the function", "--s2"), ("With the function", "--s1")])
                 + _impact_chart(risky) + "</div><div class=card>" + _table(
        ["Scenario", "Expected", "Warned", "Braked", "Closest (m)", "Result"],
        [[escape(r["name"]), {"must_avoid": "avoid the crash", "hard": "reduce the crash speed",
                              "must_ignore": "do not brake"}[r["kind"]],
          f"{r['warned']}/{r['runs']}", f"{r['braked']}/{r['runs']}", f"{r['closest_m']:.1f}", _mark(r["passed"])]
         for r in scenarios], {2, 3, 4}) + "</div>")

    parts.append("<h2>Injected faults</h2><div class=card>" + _table(
        ["Fault", "Reported after (ms)", "Safe mode after (ms)", "Mode", "Result"],
        [[escape(r["name"]), r["found_ms"], r["mode_ms"], ["off", "warn only", "full"][r["mode"]], _mark(r["passed"])]
         for r in results["faults"]], {1, 2}) + "</div>")
    blind = results["blind_radar"]
    parts.append(f"<p><b>A blind radar</b> sends correct messages, but never a target. Only the camera shows the mistake. "
                 f"On the way to a stopped car at 50 km/h, the function reports the fault {blind['before_crash_s']:.1f} s before the "
                 f"crash and switches off. It does not brake: without the radar, the distance is too uncertain. The driver must act.</p>")

    if real:
        parts.append("<h2>Real driving</h2><p>Vehicles ahead come from the nuScenes labels, not from raw radar. "
                     "The recorded car does not react to our request. The first version braked wrongly 11 times; the cause was a "
                     "geometry error (docs/bugs.md). These cases were studied in all scenes, so the validation scenes "
                     "are not an untouched test."
                     + (f" With people as targets too: {real['all']['with_people'][1]} brakings and "
                        f"{real['all']['with_people'][0]} warnings." if "with_people" in real["all"] else "")
                     + "</p><div class=card>" + _table(
            ["Scenes", "Number", "Hours", "km", "Warnings", "Brakings", "False fault reports"],
            [[name, real[name]["scenes"], f"{real[name]['hours']:.2f}", f"{real[name]['km']:.1f}",
              real[name]["warnings"], real[name]["brakings"], real[name]["false_faults"]] for name in ("training", "validation", "all")],
            {1, 2, 3, 4, 5, 6}) + "</div>")
        if results.get("virtual_ecu"):
            parts.append(_chip_section(results["virtual_ecu"]))
        if results.get("robot"):
            parts.append(_robot_section(results["robot"]))
        if results.get("crash_finder"):
            parts.append(_finder_section(results["crash_finder"]))
        if results.get("what_if"):
            parts.append(_what_if_section(results["what_if"]))
        if results.get("sensors"):
            parts.append(_sensor_section(results["sensors"]))
        if results["sweep"]:
            chosen = f"{results['limits']['brake_threshold']:g}"
            parts.append("<h2>Why this brake limit?</h2><p>The function brakes when avoiding the crash needs at least "
                         "this deceleration. A low limit brakes early, but also when nothing is wrong. "
                         "A high limit brakes late.</p><div class=three>"
                         "<div class=card>False brakings in real driving" + _columns(
                [(f"{r['limit']:g}", r["false_brakings"]) for r in results["sweep"]], chosen, "false brakings")
                + "</div><div class=card>Warnings in real driving" + _columns(
                [(f"{r['limit']:g}", r["warnings"]) for r in results["sweep"]], chosen, "warnings")
                + "</div><div class=card>Average collision speed (km/h) when the car 12 m ahead brakes hard" + _columns(
                [(f"{r['limit']:g}", r["hard_impact_kmh"]) for r in results["sweep"]], chosen, "km/h")
                + "</div></div><p class=soft>Below each column: brake limit in m/s².</p>")

    parts.append("<h2>Limits of this work</h2><ul>" + "".join(f"<li>{escape(t)}</li>" for t in results["limits_text"])
                 + "</ul>")
    return ('<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" '
            'content="width=device-width,initial-scale=1"><title>ADAS Emergency Braking Test Bench: test report</title>'
            f"<style>{STYLE}</style></head><body><main>{''.join(parts)}</main></body></html>")
