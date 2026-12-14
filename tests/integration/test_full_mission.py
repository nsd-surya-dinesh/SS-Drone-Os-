import asyncio
import json

import pytest

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.observability.audit_log import AuditLog

CONFIG = "configs/default.yaml"
SCENARIO = "scenarios/disaster_response.yaml"


@pytest.fixture(scope="module")
def mission_run(tmp_path_factory):
    out = tmp_path_factory.mktemp("mission")
    app = load_app_config(CONFIG, SCENARIO)
    controller = SwarmController(app, audit_path=out / "audit.jsonl")
    metrics = asyncio.run(controller.run())
    audit_path = out / "audit.jsonl"
    records = [json.loads(line) for line in audit_path.read_text(encoding="utf-8").splitlines()]
    return controller, metrics, records, audit_path


def test_full_disaster_mission_completes(mission_run):
    controller, metrics, _records, _path = mission_run
    assert controller.mission.status.value == "completed"
    assert controller.mission.coverage_pct() == pytest.approx(100.0)
    assert controller.mission.completion_pct() == pytest.approx(100.0)
    assert len(controller.mission.observed) == len(controller.fleet.pois)
    assert metrics["mission_completion_pct"] == pytest.approx(100.0)


def test_measured_kpis_are_present_and_plausible(mission_run):
    _controller, metrics, _records, _path = mission_run
    assert metrics["packet_delivery_ratio"] is not None
    assert 0.0 <= metrics["packet_delivery_ratio"] <= 1.0
    assert metrics["packets_sent"] > 0
    assert metrics["packets_delivered"] > 0
    assert metrics["e2e_latency_mean_s"] is not None
    assert 0.0 <= metrics["e2e_latency_mean_s"] < 5.0
    assert metrics["min_uav_separation_m"] is not None
    assert metrics["min_uav_separation_m"] >= 12.0
    assert metrics["battery_consumed_wh"] > 0
    assert metrics["commands_sent"] > 0


def test_faults_were_exercised(mission_run):
    controller, _metrics, _records, _path = mission_run
    kinds = {event.kind.value for event in controller.faults.events}
    assert "comm_lost" in kinds
    assert "critical_battery" in kinds
    assert "relay_lost" in kinds


def test_audit_journal_verifies(mission_run):
    _controller, _metrics, _records, path = mission_run
    log = AuditLog(path)
    ok, errors = log.verify()
    log.close()
    assert ok, errors


def test_no_command_reaches_hal_without_safety_approval(mission_run):
    _controller, _metrics, records, _path = mission_run
    approved: set[str] = set()
    rejected: set[str] = set()
    for record in records:
        if record["kind"] != "safety.verdict":
            continue
        payload = record["payload"]
        command = payload.get("command")
        if not command:
            continue
        cid = command["command_id"]
        (approved if payload["approved"] else rejected).add(cid)

    acks = [
        r
        for r in records
        if r["kind"] in ("hal.command_ack", "hal.setpoint_ack")
    ]
    assert acks
    for ack in acks:
        cid = ack["payload"]["command_id"]
        assert cid in approved, f"command {cid} reached HAL without safety approval"
        assert cid not in rejected, f"rejected command {cid} reached HAL"
