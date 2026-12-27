"""The same small network in PyTorch, its training, and an honest comparison with a simple rule."""
import numpy as np
import torch
from torch import nn

from brakeguard.learning.radar_net import NEAR, OWN, USED, RadarNet, Shape
from brakeguard.learning.radar_points import UNSURE, VEHICLE, RadarScene
from brakeguard.learning.whole_numbers import to_whole_numbers

MOVING_KINDS = (0, 2, 6)    # moving, oncoming, crossing moving: what the radar itself reports


class PointNet(nn.Module):
    """Every neighbour goes through the same two layers. The largest values describe the surroundings."""

    def __init__(self, shape: Shape = USED):
        super().__init__()
        self.shape, hidden = shape, shape.hidden
        self.near = nn.Sequential(nn.Linear(NEAR, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU())
        self.both = nn.Sequential(nn.Linear(OWN + hidden, hidden), nn.ReLU(), nn.Linear(hidden, 1))

    def forward(self, own: torch.Tensor, near: torch.Tensor, found: torch.Tensor) -> torch.Tensor:
        there = torch.arange(self.shape.neighbours, device=near.device)[None] < found[:, None]
        around = (self.near(near) * there[..., None]).amax(dim=1)
        return self.both(torch.cat([own, around], dim=1)).squeeze(1)

    def flat_weights(self) -> np.ndarray:
        """In the order in which the C code reads them: for each output its weights, then its offset."""
        layers = [m for part in (self.near, self.both) for m in part if isinstance(m, nn.Linear)]
        return np.concatenate([torch.cat([m.weight, m.bias[:, None]], dim=1).detach().cpu().numpy().ravel()
                               for m in layers]).astype(np.float32)


def scene_inputs(scene: RadarScene, every: int = 1, first: int = 0,
                 shape: Shape = USED) -> tuple[np.ndarray, ...]:
    """Inputs and answers of a scene. every: use only each n-th measurement, the network still sees all."""
    net, parts = RadarNet(shape=shape), []
    for i in range(len(scene.time)):
        dt = scene.time[i] - scene.time[i - 1] if i else 0.0
        net.add(scene.points[scene.measurement(i)], dt, scene.speed[i], scene.turn[i])
        if i % every == first:
            own, near, found = net.inputs()
            answer = scene.answer[scene.measurement(i)][:net.count]
            sure = answer != UNSURE
            parts.append((own[sure], near[sure], found[sure], answer[sure] == VEHICLE))
    return tuple(np.concatenate(p) for p in zip(*parts))


def mirrored(own: np.ndarray, near: np.ndarray, turned: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The road is the same from the other side: swap left and right for some points."""
    own[turned, 1] *= -1        # position to the left
    own[turned, 4] *= -1        # speed to the left
    near[turned, :, 1] *= -1
    near[turned, :, 5] *= -1
    return own, near


def learning_rate(progress: float, top: float = 1e-2) -> float:
    """Starts small, is largest after 30 % of the training, and ends close to 0."""
    if progress < 0.3:
        return top * (0.04 + 0.96 * progress / 0.3)
    return top * 0.5 * (1 + np.cos(np.pi * (progress - 0.3) / 0.7)) + 1e-6


def train(scenes: list[RadarScene], epochs: int = 12, batch: int = 1024, seed: int = 0, every: int = 1,
          at_once: int = 15, report=None, shape: Shape = USED) -> PointNet:
    """at_once: how many scenes are in memory at the same time."""
    torch.manual_seed(seed)
    order = np.random.default_rng(seed)
    sure = np.concatenate([s.answer[s.answer != UNSURE] for s in scenes])
    vehicles = max(int((sure == VEHICLE).sum()), 1)
    # Few points are on vehicles. Without this weight, "no vehicle" would almost always be a good guess.
    weight = torch.tensor(np.sqrt((len(sure) - vehicles) / vehicles), dtype=torch.float32)
    loss_of = nn.BCEWithLogitsLoss(pos_weight=weight)
    model = PointNet(shape)
    optimizer = torch.optim.AdamW(model.parameters(), lr=1e-3, weight_decay=1e-4)
    parts = -(-len(scenes) // at_once)
    for epoch in range(epochs):
        total = count = 0
        for part, chosen in enumerate(np.array_split(order.permutation(len(scenes)), parts)):
            first = int(order.integers(every))
            own, near, found, answer = (np.concatenate(p) for p in zip(*(scene_inputs(scenes[n], every, first, shape) for n in chosen)))
            pieces = np.array_split(order.permutation(len(own)), len(own) // batch + 1)
            for n, rows in enumerate(pieces):
                o, a = mirrored(own[rows], near[rows], order.random(len(rows)) < 0.5)
                for g in optimizer.param_groups:
                    g["lr"] = learning_rate((epoch + (part + n / len(pieces)) / parts) / epochs)
                loss = loss_of(model(torch.from_numpy(o), torch.from_numpy(a), torch.from_numpy(found[rows])),
                               torch.from_numpy(answer[rows].astype(np.float32)))
                optimizer.zero_grad()
                loss.backward()
                optimizer.step()
                total, count = total + loss.item() * len(rows), count + len(rows)
        if report:
            report(f"round {epoch + 1} of {epochs}: loss {total / count:.4f}")
    return model


def small_version(weights: np.ndarray, scenes: list[RadarScene], shape: Shape = USED) -> bytes:
    """The same network with 8-bit whole numbers. Some training scenes show how large the numbers become."""
    chosen = scenes[::max(len(scenes) // 20, 1)]
    own, near, found, _ = (np.concatenate(p) for p in zip(*(scene_inputs(s, every=5, shape=shape) for s in chosen)))
    return to_whole_numbers(weights, own, near, found, shape)


def scene_scores(scene: RadarScene, weights: np.ndarray | bytes, shape: Shape = USED) -> np.ndarray:
    """Score of every point, calculated by the C code."""
    net, parts = RadarNet(weights, shape), []
    for i in range(len(scene.time)):
        net.add(scene.points[scene.measurement(i)], scene.time[i] - scene.time[i - 1] if i else 0.0,
                scene.speed[i], scene.turn[i])
        parts.append(net.scores())
    return np.concatenate(parts)


def simple_rule(points: np.ndarray) -> np.ndarray:
    """The opponent without learning: what moves is a vehicle, and strong reflections come first."""
    return 100.0 * np.isin(points[:, 5], MOVING_KINDS) + points[:, 2]


def average_precision(score: np.ndarray, vehicle: np.ndarray) -> float:
    """1.0 is perfect. Pure guessing gives the share of vehicle points."""
    order = np.argsort(-score, kind="stable")
    hit = vehicle[order]
    precision = np.cumsum(hit) / np.arange(1, len(hit) + 1)
    return float((precision * hit).sum() / max(hit.sum(), 1))


def measure(points: np.ndarray, score: np.ndarray, small: np.ndarray, vehicle: np.ndarray) -> dict:
    """small: scores of the 8-bit version. Numbers for all points, and separately for things that stand still (the difficult part)."""
    result = {}
    for name, part in (("all", np.ones(len(points), bool)), ("standing", ~np.isin(points[:, 5], MOVING_KINDS))):
        yes, called = vehicle[part], score[part] > 0
        result[name] = dict(points=int(part.sum()), vehicles=int(yes.sum()),
                            network=average_precision(score[part], yes),
                            network_8bit=average_precision(small[part], yes),
                            same_answer=float(((small[part] > 0) == called).mean()),
                            simple_rule=average_precision(simple_rule(points[part]), yes),
                            guessing=float(yes.mean()),
                            found=float((called & yes).sum() / max(yes.sum(), 1)),
                            correct=float((called & yes).sum() / max(called.sum(), 1)))
    return result
