"""How far apart in time are radar and camera? Needs only the nuScenes tables."""
from nuscenes.nuscenes import NuScenes

from brakeguard.config import load_data_config
from brakeguard.data.timing import scene_timing


def main() -> None:
    root, version = load_data_config()
    nusc = NuScenes(version=version, dataroot=str(root), verbose=False)
    print(f"{'scene':<12}{'samples':>8}{'mean ms':>9}{'max ms':>8}{'top km/h':>10}{'worst shift m':>15}")
    for scene in nusc.scene:
        t = scene_timing(nusc, scene)
        print(f"{t.name:<12}{t.samples:>8}{t.mean_abs_ms:>9.1f}{t.max_abs_ms:>8.1f}"
              f"{t.top_speed_kmh:>10.1f}{t.worst_shift_m:>15.2f}")


if __name__ == "__main__":
    main()
