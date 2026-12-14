import json

from drone_os.core.models import Vec3
from drone_os.observability.audit_log import AuditLog
from drone_os.observability.metrics import MetricsCollector
from tests.support import feed_telemetry, make_fleet


def test_audit_hash_chain_and_reopen(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = AuditLog(path)
    log.append("test.one", {"a": 1}, 0.0, actor="tester")
    log.append("test.two", {"b": [1, 2, 3]}, 1.0, actor="tester")
    log.append("test.three", {"c": "x"}, 2.0, actor="tester")
    ok, errors = log.verify()
    assert ok and not errors
    assert log.count == 3
    log.close()

    reopened = AuditLog(path)
    reopened.append("test.four", {"d": True}, 3.0, actor="tester")
    assert reopened.count == 4
    ok, _ = reopened.verify()
    assert ok
    reopened.close()


def test_audit_detects_tampering(tmp_path):
    path = tmp_path / "audit.jsonl"
    log = AuditLog(path)
    log.append("test.one", {"a": 1}, 0.0)
    log.append("test.two", {"b": 2}, 1.0)
    log.close()

    lines = path.read_text(encoding="utf-8").splitlines()
    entry = json.loads(lines[0])
    entry["payload"]["a"] = 999
    lines[0] = json.dumps(entry, sort_keys=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    check = AuditLog(path)
    ok, errors = check.verify()
    assert not ok
    assert any("hash mismatch" in e for e in errors)
    check.close()


def test_metrics_are_none_without_evidence():
    collector = MetricsCollector()
    fleet = make_fleet(1)
    snap = collector.observe(0.0, fleet, None, None, {}, None, 0, 0)
    assert snap.packet_delivery_ratio is None
    assert snap.e2e_latency_mean_s is None
    assert snap.coverage_pct is None
    assert snap.min_uav_separation_m is None


def test_metrics_from_measured_inputs():
    collector = MetricsCollector()
    fleet = make_fleet(2, positions=[Vec3(0, 0, 30), Vec3(25, 0, 30)])
    for uid in fleet.uavs:
        feed_telemetry(fleet, uid, now_s=1.0, position=fleet.uav(uid).position)
    mesh_summary = {
        "unique_sent": 10,
        "delivered": 8,
        "pdr": 0.8,
        "queued_packets": 1,
        "latency": {"count": 8, "mean_s": 0.4, "p95_s": 0.9, "max_s": 1.2},
    }
    snap = collector.observe(5.0, fleet, 75.0, 66.0, mesh_summary, 3.5, 3, 2)
    assert snap.packet_delivery_ratio == 0.8
    assert snap.e2e_latency_mean_s == 0.4
    assert snap.e2e_latency_p95_s == 0.9
    assert snap.coverage_pct == 75.0
    assert snap.relay_recovery_time_s == 3.5
    assert snap.min_uav_separation_m == 25.0
    assert snap.battery_consumed_wh >= 0
