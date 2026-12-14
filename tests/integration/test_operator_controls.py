import asyncio

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.observability.audit_log import AuditLog


def test_operator_hold_resume_and_rtl(tmp_path):
    app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
    controller = SwarmController(app, audit_path=tmp_path / "audit.jsonl")

    async def flow():
        await controller.start()
        for t in range(1, 61):
            await controller.tick(float(t), 1.0)
        assert controller.fleet.airborne(), "mission should have UAVs airborne"
        results = await controller.emergency_hold("tester")
        assert results and all(results)
        assert controller.mission.status.value == "paused"
        await controller.tick(61.0, 1.0)
        for uav in controller.fleet.airborne():
            assert uav.mode.value == "hold"

        controller.resume_mission(61.0)
        assert controller.mission.status.value == "running"
        for t in range(62, 71):
            await controller.tick(float(t), 1.0)

        rtl = await controller.request_rtl_all("tester")
        assert rtl and any(rtl)
        assert controller.mission.status.value == "aborted"
        for t in range(72, 95):
            await controller.tick(float(t), 1.0)
        assert not any(u.mode.value == "flying" for u in controller.fleet.uavs.values())
        await controller.shutdown()

    asyncio.run(flow())
    log = AuditLog(tmp_path / "audit.jsonl")
    ok, errors = log.verify()
    log.close()
    assert ok, errors
