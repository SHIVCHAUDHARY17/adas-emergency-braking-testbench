"""Where are the three front radars mounted in each scene? Writes outputs/radar_mounts.json. Needs the large tables."""
import json

from brakeguard.config import PROJECT_ROOT, load_data_config
from brakeguard.data.label_tables import stream_records, yaw_of


def main() -> None:
    root, _ = load_data_config()
    tables = root / "v1.0-trainval"
    names = {s["token"]: s["name"] for s in stream_records(tables / "scene.json")}
    scene_of = {s["token"]: names[s["scene_token"]] for s in stream_records(tables / "sample.json")}
    channel = {s["token"]: s["channel"] for s in stream_records(tables / "sensor.json")}
    mount = {c["token"]: (channel[c["sensor_token"]], [*c["translation"][:2], yaw_of(c["rotation"])])
             for c in stream_records(tables / "calibrated_sensor.json")}
    result = {}
    for d in stream_records(tables / "sample_data.json", must_contain=b"samples/RADAR_FRONT"):
        name, place = mount[d["calibrated_sensor_token"]]
        result.setdefault(scene_of[d["sample_token"]], {})[name] = place
    (PROJECT_ROOT / "outputs" / "radar_mounts.json").write_text(json.dumps(result), encoding="utf-8")
    print(f"{len(result)} scenes")


if __name__ == "__main__":
    main()
