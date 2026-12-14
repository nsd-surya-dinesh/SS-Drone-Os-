"""Four-UAV disaster-response validation run (pure software simulation).

Trims the standard disaster scenario to four vehicles (three scouts + one
relay), runs the full single-controller stack and records measured KPIs,
resource use and audit integrity as JSON evidence.

    python tools/validation/four_uav_mission.py
"""

from __future__ import annotations

import json
import os
import platform
import time
from pathlib import Path

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.observability.audit_log import AuditLog

EVIDENCE = Path(os.environ.get("SS_EVIDENCE_DIR", "docs/evidence/validation"))
KEEP = {"scout-01", "scout-02", "scout-03", "relay-01"}


def peak_rss_mb() -> float | None:
    try:
        import resource

        return round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 2)
    except Exception:
        return None


def total_ram_gb() -> float | None:
    try:
        import os

        return round(
            os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / (1024**3), 2
        )
    except Exception:
        return None


def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    audit_path = EVIDENCE / "four_uav_audit.jsonl"
    if audit_path.exists():
        audit_path.unlink()
    app = load_app_config("configs/default.yaml", "scenarios/disaster_response.yaml")
    app.fleet.uavs = [u for u in app.fleet.uavs if u.id in KEEP]
    assert len(app.fleet.uavs) == 4
    ctrl = SwarmController(app, audit_path=audit_path)

    max_queued = 0
    separations: list[float] = []
    geofence_alerts = 0
    wall0 = time.perf_counter()
    cpu0 = time.process_time()
    ctrl_async = None

    import asyncio

    async def flow() -> None:
        nonlocal max_queued, geofence_alerts, ctrl_async
        ctrl_async = ctrl
        await ctrl.start()
        for t in range(1, 1500):
            await ctrl.tick(float(t), 1.0)
            max_queued = max(max_queued, ctrl.mesh.queued)
            sep = ctrl.fleet.min_pairwise_separation()
            if sep is not None:
                separations.append(sep)
            if ctrl.finalized and ctrl.all_grounded():
                break
        await ctrl.shutdown()

    asyncio.run(flow())
    wall_s = time.perf_counter() - wall0
    cpu_s = time.process_time() - cpu0

    log = AuditLog(audit_path)
    audit_ok, audit_errors = log.verify()
    audit_records = log.count
    log.close()

    records = [json.loads(line) for line in audit_path.read_text(encoding="utf-8").splitlines()]
    geofence_alerts = sum(
        1
        for r in records
        if r["kind"] == "safety.monitor_alert"
        and r["payload"].get("kind") == "geofence_breach"
    )
    setpoint_uavs = sorted(
        {
            r["payload"]["uav_id"]
            for r in records
            if r["kind"] == "hal.setpoint_ack" and r["payload"].get("accepted")
        }
    )
    fault_kinds = sorted({e.kind.value for e in ctrl.faults.events})
    mission = ctrl.mission.summary()
    metrics = ctrl.metrics.to_dict()
    mesh = ctrl.mesh.summary()
    relays = ctrl.relays.summary()
    recovery_commands: dict[str, int] = {}
    for record in records:
        if record["kind"] == "hal.command_ack" and record["payload"].get("accepted"):
            kind = record["payload"].get("kind", "unknown")
            recovery_commands[kind] = recovery_commands.get(kind, 0) + 1

    checks = {
        "four_uavs": len(ctrl.fleet.uavs) == 4,
        "mission_completed": mission["status"] == "completed",
        "coverage_100": (mission["coverage_pct"] or 0) >= 100.0,
        "urgent_poi_observed": "poi-trapped-01" in ctrl.mission.observed,
        "urgent_preemption": mission["preemptions"] > 0,
        "critical_battery_exercised": "critical_battery" in fault_kinds,
        "pdr_measured": metrics.get("packet_delivery_ratio") is not None,
        "latency_measured": metrics.get("e2e_latency_mean_s") is not None,
        "min_separation_ok": bool(separations)
        and min(separations) >= ctrl.fleet.min_separation_m,
        "battery_consumed": metrics.get("battery_consumed_wh", 0) > 0,
        "link_outage_exercised": "comm_lost" in fault_kinds,
        "store_and_forward_used": max_queued > 0,
        "vehicle_specific_commands": len(setpoint_uavs) >= 2,
        "no_geofence_breach": geofence_alerts == 0,
        "audit_ok": audit_ok,
    }
    report = {
        "run_id": f"four-uav-{int(time.time())}",
        "kind": "pure software simulation (not SITL, not hardware)",
        "at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "platform": platform.platform(),
        "cpu_count": __import__("os").cpu_count(),
        "ram_gb": total_ram_gb(),
        "uavs": sorted(ctrl.fleet.uavs),
        "result": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "mission": mission,
        "metrics": metrics,
        "mesh": mesh,
        "relays": relays,
        "fault_kinds": fault_kinds,
        "recovery_commands": recovery_commands,
        "max_queued_packets": max_queued,
        "min_separation_m": round(min(separations), 3) if separations else None,
        "geofence_alerts": geofence_alerts,
        "setpoint_uavs": setpoint_uavs,
        "audit": {"records": audit_records, "ok": audit_ok, "errors": audit_errors},
        "resources": {
            "wall_time_s": round(wall_s, 3),
            "cpu_time_s": round(cpu_s, 3),
            "peak_rss_mb": peak_rss_mb(),
        },
    }
    (EVIDENCE / "four_uav_mission.json").write_text(
        json.dumps(report, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps({k: report[k] for k in ("result", "checks", "metrics", "resources")}, indent=2))
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

