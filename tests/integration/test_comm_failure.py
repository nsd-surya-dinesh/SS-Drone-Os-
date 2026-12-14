import asyncio

from drone_os.config import load_app_config
from drone_os.controller import SwarmController


def test_link_outage_and_store_and_forward_recovery(tmp_path):
    app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
    controller = SwarmController(app, audit_path=tmp_path / "audit.jsonl")
    assert app.mission is not None
    assert any(e.type == "link_outage" and e.uav_id == "scout-02" for e in app.mission.events)

    async def flow():
        await controller.start()
        for t in range(1, 261):
            await controller.tick(float(t), 1.0)
        uav = controller.fleet.uav("scout-02")
        assert uav.link_outage
        assert controller.mesh.queued > 0, "packets should be held while the node is dark"
        comm_events = [e for e in controller.faults.events if e.kind.value == "comm_lost"]
        assert comm_events, "heartbeat loss must be detected"
        queued_during_outage = set(controller.mesh.queued_ids)
        assert queued_during_outage

        for t in range(261, 330):
            await controller.tick(float(t), 1.0)
        assert not controller.fleet.uav("scout-02").link_outage
        recovered = queued_during_outage & set(controller.mesh.tracker.deliveries)
        assert recovered, "store-and-forward should deliver held packets after recovery"
        summary = controller.mesh.summary()
        assert summary["pdr"] is not None
        assert 0.0 < summary["pdr"] <= 1.0
        await controller.shutdown()

    asyncio.run(flow())
