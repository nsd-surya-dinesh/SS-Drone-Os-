import asyncio
import json

from drone_os.config import load_app_config
from drone_os.controller import SwarmController


def run_short(tmp_path, seconds=200):
    app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
    controller = SwarmController(app, audit_path=tmp_path / "audit.jsonl")
    separations = []

    async def flow():
        await controller.start()
        for t in range(1, seconds + 1):
            await controller.tick(float(t), 1.0)
            sep = controller.fleet.min_pairwise_separation()
            if sep is not None:
                separations.append(sep)
        await controller.shutdown()

    asyncio.run(flow())
    return controller, separations


def test_multi_uav_run_is_deterministic(tmp_path):
    a, _ = run_short(tmp_path / "a")
    b, _ = run_short(tmp_path / "b")
    snap_a = json.dumps(a.fleet.snapshot(), sort_keys=True, default=str)
    snap_b = json.dumps(b.fleet.snapshot(), sort_keys=True, default=str)
    assert snap_a == snap_b
    assert a.metrics.to_dict()["packets_sent"] == b.metrics.to_dict()["packets_sent"]


def test_separation_is_never_breached(tmp_path):
    controller, separations = run_short(tmp_path)
    assert separations
    assert min(separations) >= controller.fleet.min_separation_m


def test_positions_remain_finite(tmp_path):
    controller, _ = run_short(tmp_path)
    for uav in controller.fleet.uavs.values():
        assert uav.position.is_finite()
        assert uav.battery.remaining_wh >= 0
