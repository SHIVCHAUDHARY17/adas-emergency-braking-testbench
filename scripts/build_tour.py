"""Builds docs/tour.html, the page for presentations. All numbers come from the result files in docs/."""
import json

from brakeguard.can_io.codec import RADAR, Sender
from brakeguard.config import PROJECT_ROOT
from brakeguard.controller import load_limits, needed_decel

DOCS = PROJECT_ROOT / "docs"
ROOMS = {"wall": "Wall", "person": "Person steps in", "person_late": "Person steps in too late", "blind": "Laser scanner blind",
         "corridor": "Narrow corridor", "curve": "Curve"}


def read(name: str):
    return json.loads((DOCS / f"{name}.json").read_text(encoding="utf-8"))


def collect() -> dict:
    results, what_if, history, chip = read("results"), read("what_if"), read("history"), read("virtual_ecu")
    safety, mutation, sensors, robot = read("safety"), read("mutation"), read("sensor_results"), read("robot")
    now, people = what_if["with crossing prediction"]["kinds"], what_if["with people"]["kinds"]
    snow = [what_if[f"snow, road {k}"]["kinds"]["all"]["avoided"] for k in ("unknown", "known")]
    real, crashes = results["real"]["all"], now["all"]["crashes"]
    old = history["what_if_prevented"]
    if (old[-1]["all"], old[-1]["crossing"]) != (now["all"]["avoided"], now["crossing"]["avoided"]):
        raise ValueError("docs/history.json does not end with the current result")
    bugs = {k: sum(f[k] for f in mutation["files"].values()) for k in ("bugs", "found")}
    first_found, first_bugs = history["bugs_noticed_first_time"]
    speed_limit = next(s for s in results["crash_finder"]["singles"] if s["name"] == "closing_scale")
    fused = sensors["methods"]["radar + camera"]
    number = lambda n: f"{n:,}"
    net, chip_net, loop, alone = read("radar_net"), read("radar_net_chip"), read("chip_in_the_loop"), read("radar_only")["validation"]
    plain, taught = alone["methods"]["radar only"], alone["methods"]["network, no oncoming"]
    road = read("remaining")["road"]["recorded"]
    sure = read("how_sure")["prevented"]["all"]
    if loop["different"] or not all(r["passed"] for r in loop["scenarios"] + loop["faults"]):
        raise ValueError("docs/chip_in_the_loop.json has failures, the text of the page would be wrong")
    return dict(
        crashes=crashes, scenes=real["scenes"],
        versions=[dict(name="Switched off", prevented=0, text="The car simply hits what is in its way.")] + [
            dict(name=v["version"], prevented=v["all"], text=t) for v, t in zip(old, (
                "It only looks at vehicles that are already in front of us.",
                "It also sees that a crossing car will be in our way soon.",
                f"A search for weak points found two of them. False brakings in {real['km']:.1f} km of normal driving: {real['brakings']}."))],
        places=[
            dict(art="pc", name="On the PC", text=f"Tested with {number(what_if['with crossing prediction']['runs'])} replayed drives, simulation and faults."),
            dict(art="web", name="In the browser", text='As WebAssembly. <a href="demo.html">Try to make it crash.</a>'),
            dict(art="chip", name="On a chip", text=f"Simulated STM32H753. {number(chip['sent'])} CAN messages, {chip['different']} different from the PC."),
            dict(art="fmu", name="For Simulink", text="As an FMU package. Checked on Linux and Windows, not yet opened in Simulink."),
            dict(art="robot", name="On a robot", text=f"As a ROS 2 node. {sum(r['passed'] for r in robot)} of {len(robot)} situations as expected.")],
        stories=[
            dict(title="It braked for parked trucks", before=history["false_brakings_first_version"], after=real["brakings"],
                 of=history["false_brakings_first_version"], show="#", label=f"False brakings in {real['km']:.1f} km of real driving",
                 text="Long trucks beside the road seemed to reach into our lane. The simulation has one lane, so only real drives could show this. It was a geometry mistake."),
            dict(title="It ignored cars from the side", before=old[0]["crossing"], after=now["crossing"]["avoided"], of=now["crossing"]["crashes"],
                 show=f"# of {now['crossing']['crashes']}", label="Crashes with crossing vehicles prevented",
                 text="In a normal recording nobody crashes, so nobody notices. The replay with a distracted driver showed it."),
            dict(title="A small speed error was enough", before=history["speed_error_that_caused_a_crash_percent"],
                 after=round(100 * (1 - speed_limit["fails_at"])), of=20, show="# %", label="Radar speed error that it survives",
                 text="A search tried thousands of small problems until the car crashed. It found a weak filter and a wait of 0.23 s. Both are fixed."),
            dict(title="Green tests that missed bugs", before=round(100 * first_found / first_bugs), after=round(100 * bugs["found"] / bugs["bugs"]),
                 of=100, show="# %", label="Bugs put in on purpose that the tests notice",
                 text=f"All tests passed. Then a script put {number(first_bugs)} small bugs into the C code, one at a time. {first_bugs - first_found} were not noticed.")],
        learning=dict(
            text=f"A radar measures distance and speed, but a sign and a car look alike. A small neural network ({number(net['weights'])} weights, "
                 f"trained on {net['training_scenes']} scenes) learned to tell most of them apart. "
                 f"Tested on {alone['scenes']} other scenes, without a camera. \"With\" means: with the network, and oncoming traffic is ignored.",
            points=[dict(label="Targets where nothing is", before=round(plain["extra_percent"]), after=round(taught["extra_percent"]), of=100, show="# %"),
                    dict(label="Vehicle ahead found", before=round(plain["found_percent"]), after=round(taught["found_percent"]), of=100, show="# %"),
                    dict(label=f"False brakings in {alone['km']:.1f} km", before=plain["brakings"], after=taught["brakings"], of=10, show="#")],
            end=f"{taught['brakings']} false brakings are still too many. So the brake does not trust the network yet: without the camera, the car only warns."),
        robot=[dict(name=label, command=r["command"], walls=r["walls"], states=r["states"], trace=r["trace"],
                    wallAt=r["walls"][0][0] - 0.25 if r["scenario"] in ("wall", "blind") else None)
               for key, label in ROOMS.items() for r in robot if r["scenario"] == key],
        fields=[
            dict(name="Automotive testing", points=[
                ["Real drives, replayed", f"{real['scenes']} scenes and {real['km']:.1f} km. The driver stops reacting, and our braking changes what happens."],
                ["Faults on purpose", f"{sum(f['passed'] for f in results['faults'])} of {len(results['faults'])} sensor and message faults are reported, and the function goes into a safe mode."],
                ["The chip brakes the car", f"Closed loop with a simulated chip and a simulated car (virtual HiL): {len(loop['scenarios'])} scenarios and {len(loop['faults'])} faults passed, {number(loop['steps'])} decisions identical to the PC."]]),
            dict(name="Embedded", points=[
                ["Small C code", f"C99, no memory allocation. The whole control unit program has {chip['program_bytes'] / 1000:.1f} kB."],
                ["CAN, diagnostics and tuning", "Own message file (DBC) with checksum and counter. Faults can be read over UDS. Limits can be tuned over XCP with an A2L file, as with CANape."],
                ["Watchdog", f"If the program hangs, the chip restarts. The longest silence was {chip['watchdog']['longest_silence_ms']:.0f} ms."]]),
            dict(name="Computer vision and radar", points=[
                ["Camera and radar together", f"Compared with human labels in {sensors['scenes']} scenes: {fused['found_percent']:.0f} % of the vehicles found, median distance error {fused['gap_error_m']:.1f} m."],
                ["Tracking and prediction", f"Kalman filter, and a look 2.5 s ahead for crossing traffic. {people['person']['avoided']} of {people['person']['crashes']} crashes with people prevented."],
                ["An own neural network", f"PyTorch for the training, C for the car. With 8-bit numbers it needs {net['bytes_8bit'] / 1000:.1f} kB, and the simulated chip gives the same answers as the PC in {chip_net['measurements']} real measurements."]]),
            dict(name="Robotics", points=[
                ["ROS 2 in C++", "Laser scanner, depth camera and odometry in, a safe speed out. The logic is separate from ROS and has its own tests."],
                ["Curved paths", "The free distance follows the curve that the robot is going to drive."],
                ["No driver", "If a sensor fails, a car function may switch off. A robot must stop."]]),
            dict(name="Functional safety", points=[
                ["From danger to test", f"{safety['proved']} of {safety['requirements']} safety requirements are linked to code and passed tests. A script checks every link."],
                ["How good are the tests?", f"Every line of the C code is reached, and {sum(c['mcdc'][0] for c in safety['coverage'].values())} of {sum(c['mcdc'][1] for c in safety['coverage'].values())} conditions (MC/DC)."],
                ["Open gaps are written down", f"{safety['gaps']} of them, each with a plan or a reason."]])],
        limits=[
            "It never ran in a real car, on a real chip or on a real robot.",
            "In the crash numbers, other drivers do not react. The improvements were made after looking at the same scenes.",
            f"The {real['scenes']} scenes use human labels. Real radar and camera together run on {sensors['scenes']} scenes, and there about 4 in 10 vehicles are missed.",
            f"The {crashes} crashes come from only {sure['scenes']} scenes. Counted per scene, the true share of prevented crashes is "
            f"about {100 * sure['range'][0]:.0f} to {100 * sure['range'][1]:.0f} %.",
            f"In {crashes - road['crashes']} of the {crashes} crashes, our car has already passed the end of the recorded road, and it is assumed to go straight on. "
            f"On recorded road alone, {road['prevented']} of {road['crashes']} are prevented.",
            f"None of the {now['oncoming']['crashes']} crashes with oncoming vehicles is prevented.",
            f"On snow it prevents {snow[0]} of {crashes} crashes if nobody knows the road. With this information it is {snow[1]}.",
            "It is a student project. No safety expert has reviewed it."])


def check_example() -> None:
    """The example in the text must fit the real code."""
    message = Sender(RADAR).frame(Gap=20.0, ClosingSpeed=13.89, TargetValid=1).data
    limits = load_limits()
    need = needed_decel(20.0, 13.89, limits["brake_delay_s"], limits["standstill_gap_m"])
    page = (PROJECT_ROOT / "web" / "tour.html").read_text(encoding="utf-8")
    for text in (message.hex(" ").upper(), f"= {need:.1f} m/s²"):
        if text not in page:
            raise ValueError(f"The example in web/tour.html is wrong, it must contain: {text}")


def main() -> None:
    check_example()
    page = (PROJECT_ROOT / "web" / "tour.html").read_text(encoding="utf-8")
    page = page.replace("/*DATA*/", "const DATA = " + json.dumps(collect(), ensure_ascii=False).replace("</", "<\\/") + ";")
    (DOCS / "tour.html").write_text(page, encoding="utf-8")
    print(f"docs/tour.html, {len(page) // 1024} KB")


if __name__ == "__main__":
    main()
