"""Operator command-line interface.

Examples
--------
Run the disaster-response scenario in pure simulation and write evidence::

    python -m drone_os.ui.cli run --scenario scenarios/disaster_response.yaml --out runs/demo

Verify the append-only audit journal afterwards::

    python -m drone_os.ui.cli verify --audit runs/demo/audit.jsonl

Operator controls can be injected at simulated times during a run::

    python -m drone_os.ui.cli run --hold-at 200 --resume-at 230 --rtl-at 500
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
from pathlib import Path

from ..config import load_app_config
from ..controller import SwarmController, TickReport


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ss-drone", description="SS Drone OS operator interface"
    )
    parser.add_argument("--version", action="version", version="SS Drone OS 0.3.0rc1")
    sub = parser.add_subparsers(dest="command", required=True)

    run = sub.add_parser("run", help="run a mission")
    run.add_argument("--config", default="configs/default.yaml")
    run.add_argument("--scenario", default=None)
    run.add_argument("--backend", choices=["simulation", "ardupilot", "px4"], default=None)
    run.add_argument("--duration", type=float, default=None, help="simulated seconds")
    run.add_argument("--dt", type=float, default=None, help="control step seconds")
    run.add_argument("--out", default="runs/latest", help="evidence output directory")
    run.add_argument("--quiet", action="store_true")
    run.add_argument("--json", action="store_true", help="print the final status as JSON")
    run.add_argument("--hold-at", type=float, default=None, help="operator emergency hold at t")
    run.add_argument("--resume-at", type=float, default=None, help="resume mission at t")
    run.add_argument("--rtl-at", type=float, default=None, help="operator RTL ALL at t")
    run.add_argument("--arm-at", type=float, default=None, help="operator arming at t (SITL only)")

    verify = sub.add_parser("verify", help="verify an audit journal hash chain")
    verify.add_argument("--audit", default="runs/latest/audit.jsonl")

    metrics = sub.add_parser("metrics", help="print a saved metrics/status file")
    metrics.add_argument("--file", default="runs/latest/metrics.json")

    cv = sub.add_parser("cv-monitor", help="subscribe to the Pi CV event stream")
    cv.add_argument("--config", default="configs/cv_default.yaml")
    cv.add_argument("--once", action="store_true", help="print health and exit")

    cv_server = sub.add_parser("cv-server", help="run the laptop CV GCS endpoint")
    cv_server.add_argument("--config", default="configs/cv_default.yaml")

    review = sub.add_parser("cv-review", help="record an operator decision on a visual event")
    review.add_argument("--config", default="configs/cv_default.yaml")
    review.add_argument("--event-id", required=True)
    review.add_argument("--status", choices=["CONFIRMED", "REJECTED", "UNCERTAIN"], required=True)
    review.add_argument("--note", default="")

    publish = sub.add_parser(
        "cv-publish", help="publish laptop webcam CV frames/events to the GCS"
    )
    publish.add_argument("--config", default="configs/cv_laptop_webcam.yaml")
    publish.add_argument("--max-frames", type=int, default=None,
                         help="stop after N processed frames (finite smoke test)")
    publish.add_argument("--health-every", type=int, default=10,
                         help="publish health every N processed frames")

    return parser


def _backend_label(ctrl) -> str:
    hal = ctrl.hal
    if hal.is_simulated:
        return "SIMULATION (pure Python; not SITL, not hardware)"
    if getattr(ctrl.app.backend.mavlink, "sitl", False):
        return f"{hal.backend_name.upper()} SITL (virtual autopilot; no hardware)"
    return "HARDWARE LINK (flight disabled; hardware not tested)"


def _format_fleet_row(uav) -> str:
    gps = "OK" if uav.last_telemetry_s >= 0 else "--"
    link = "UP" if uav.route_to_base and not uav.link_outage else "DOWN"
    return (
        f"  {uav.uav_id:10s} {uav.mode.value:9s} "
        f"arm={'Y' if uav.armed else 'n'} "
        f"batt={uav.battery.pct:5.1f}% gps={gps:2s} "
        f"link={link:4s} q={uav.link_quality:.2f} "
        f"poi={uav.assigned_poi or '-'}"
    )


def _dashboard_printer(interval_s: float, quiet: bool, controller):
    last = {"t": -1e9}
    shown_faults = {"n": 0}

    def on_tick(report: TickReport) -> None:
        if quiet or report.time_s - last["t"] < interval_s:
            return
        last["t"] = report.time_s
        m = report.metrics
        print(
            f"t={report.time_s:6.0f}s {report.mission_status.value:9s} "
            f"coverage={_fmt(m.get('coverage_pct'), '%')} "
            f"pdr={_fmt(m.get('packet_delivery_ratio'))} "
            f"airborne={m.get('airborne_uavs', 0)} "
            f"minsep={_fmt(m.get('min_uav_separation_m'), ' m')} "
            f"batt={m.get('battery_consumed_wh', 0):6.1f}Wh "
            f"faults={m.get('fault_events', 0)}"
        )
        print(f"  backend: {_backend_label(controller)}")
        for uav in sorted(controller.fleet.uavs.values(), key=lambda u: u.uav_id):
            print(_format_fleet_row(uav))
        events = controller.faults.events
        while shown_faults["n"] < len(events):
            event = events[shown_faults["n"]]
            shown_faults["n"] += 1
            print(
                f"  ! {event.at_s:7.1f}s {event.uav_id:10s} "
                f"{event.kind.value} ({event.severity.value}) {event.detail}"
            )

    return on_tick


def _fmt(value, suffix: str = "") -> str:
    if value is None:
        return "n/a"
    if isinstance(value, float):
        return f"{value:.2f}{suffix}"
    return f"{value}{suffix}"


async def _run_mission(args: argparse.Namespace) -> int:
    app = load_app_config(args.config, args.scenario)
    if args.backend:
        app.backend.type = args.backend
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    controller = SwarmController(
        app,
        audit_path=out / "audit.jsonl",
    )
    printer = _dashboard_printer(
        app.observability.dashboard_interval_s, args.quiet, controller
    )
    controls = {
        "hold": args.hold_at,
        "resume": args.resume_at,
        "rtl": args.rtl_at,
        "arm": args.arm_at,
    }
    fired = {k: False for k in controls}

    async def on_tick(report: TickReport) -> None:
        printer(report)
        for name, at in controls.items():
            if at is not None and not fired[name] and report.time_s >= at:
                fired[name] = True
                if name == "hold":
                    results = await controller.emergency_hold("cli-operator")
                    print(f"t={report.time_s:.0f}s operator HOLD accepted={sum(results)}/{len(results)}")
                elif name == "rtl":
                    results = await controller.request_rtl_all("cli-operator")
                    print(f"t={report.time_s:.0f}s operator RTL ALL accepted={sum(results)}/{len(results)}")
                elif name == "arm":
                    results = await controller.arm_all("cli-operator")
                    print(f"t={report.time_s:.0f}s operator ARM accepted={sum(results)}/{len(results)}")
                else:
                    controller.resume_mission(report.time_s)
                    print(f"t={report.time_s:.0f}s operator resumed mission")

    # The sync callback cannot await, so the run loop is driven here.
    await controller.start()
    if not controller.hal.is_simulated:
        print(
            "MAVLink backend active: vehicles remain disarmed and non-flight unless "
            "--arm-at is used and mavlink.allow_arming permits it.",
            file=sys.stderr,
        )
    duration = args.duration if args.duration is not None else controller.mission_spec.duration_s
    dt = args.dt or controller.dt_s
    now = 0.0
    landing_deadline: float | None = None
    hard_limit = duration
    while now < hard_limit:
        now += dt
        report = await controller.tick(now, dt)
        await on_tick(report)
        if controller.finalized:
            if landing_deadline is None:
                landing_deadline = now + 240.0
                hard_limit = max(hard_limit, landing_deadline)
            if controller.all_grounded() or now >= landing_deadline:
                break
        if not controller.hal.is_simulated:
            await asyncio.sleep(dt)
    metrics_path = controller.write_metrics(out / "metrics.json")
    await controller.shutdown()

    status = controller.status()
    if args.json:
        print(json.dumps(status, indent=2, default=str))
    else:
        m = status["metrics"]
        print("\n=== SS Drone OS run summary ===")
        print(f"backend:            {status['backend']}")
        print(f"simulated time:     {status['time_s']:.1f} s")
        print(f"mission status:     {status['mission']['status']}")
        print(f"coverage:           {_fmt(m.get('coverage_pct'), '%')}")
        print(f"completion:         {_fmt(m.get('mission_completion_pct'), '%')}")
        print(f"packet delivery:    {_fmt(m.get('packet_delivery_ratio'))}")
        print(f"e2e latency mean:   {_fmt(m.get('e2e_latency_mean_s'), ' s')}")
        print(f"min UAV separation: {_fmt(m.get('min_uav_separation_m'), ' m')}")
        print(f"battery consumed:   {m.get('battery_consumed_wh', 0):.1f} Wh")
        print(f"relay recovery:     {_fmt(m.get('relay_recovery_time_s'), ' s')}")
        print(f"commands:           {m.get('commands_sent', 0)} sent / "
              f"{m.get('commands_rejected', 0)} rejected / "
              f"{m.get('commands_deferred', 0)} deferred")
        print(f"faults:             {m.get('fault_events', 0)}")
        print(f"metrics written:    {metrics_path}")
        print(f"audit journal:      {out / 'audit.jsonl'}")
    return 0


def _verify(args: argparse.Namespace) -> int:
    from ..observability.audit_log import AuditLog

    path = Path(args.audit)
    if not path.exists():
        print(f"audit journal not found: {path}", file=sys.stderr)
        return 2
    log = AuditLog(path)
    ok, errors = log.verify()
    log.close()
    if ok:
        print(f"audit journal OK: {path} ({log.count} records, hash chain intact)")
        return 0
    print(f"audit journal FAILED verification: {path}", file=sys.stderr)
    for err in errors:
        print(f"  - {err}", file=sys.stderr)
    return 1


def _metrics(args: argparse.Namespace) -> int:
    path = Path(args.file)
    if not path.exists():
        print(f"metrics file not found: {path}", file=sys.stderr)
        return 2
    data = json.loads(path.read_text(encoding="utf-8"))
    print(json.dumps(data, indent=2))
    return 0


def _cv_monitor(args: argparse.Namespace) -> int:
    import json
    import websockets

    from ..cv.config import load_cv_config
    from ..cv.communication.protocol import parse_message
    from ..ui.cv_dashboard import fetch_health, render_event, render_health

    config = load_cv_config(args.config)
    print(json.dumps(fetch_health(config), indent=2, default=str))
    if args.once:
        return 0
    url = (
        f"ws://{config.network.host}:{config.network.port}"
        f"{config.network.ws_path}?token={config.network.api_token}"
    )

    async def listen() -> None:
        async with websockets.connect(url) as ws:
            print("CV event stream connected", flush=True)
            async for raw in ws:
                try:
                    message = parse_message(json.loads(raw))
                except Exception as exc:
                    print(f"invalid message: {exc}", flush=True)
                    continue
                if message.kind == "event":
                    print(render_event(message.event), flush=True)
                elif message.kind == "health":
                    print(render_health(message.health), flush=True)

    asyncio.run(listen())
    return 0


def _cv_server(args: argparse.Namespace) -> int:
    import uvicorn

    from ..cv.communication.server import CommunicationServer
    from ..cv.config import load_cv_config

    config = load_cv_config(args.config)
    server = CommunicationServer(config)
    uvicorn.run(
        server.app,
        host="0.0.0.0",
        port=config.network.port,
        log_level="info",
        loop="asyncio",
    )
    return 0


def _cv_review(args: argparse.Namespace) -> int:
    from ..cv.config import load_cv_config
    from ..ui.cv_dashboard import submit_review

    config = load_cv_config(args.config)
    result = submit_review(config, args.event_id, args.status, args.note)
    print(json.dumps(result, indent=2, default=str))
    return 0


def _cv_publish(args: argparse.Namespace) -> int:
    import json
    import os
    from pathlib import Path

    from ..cv.publisher import CVPublisher
    from ..observability.audit_log import AuditLog

    audit_path = Path(
        os.environ.get("SS_CV_AUDIT", "docs/evidence/phase3_live_webcam/publisher_audit.jsonl")
    )
    audit_path.parent.mkdir(parents=True, exist_ok=True)
    log = AuditLog(audit_path)
    try:
        publisher = CVPublisher.from_config(
            args.config, audit=log, health_every=args.health_every
        )
        print("CV publisher startup:")
        for key, value in publisher.diagnostics().items():
            print(f"  {key}: {value}")

        try:
            summary = asyncio.run(publisher.run(max_frames=args.max_frames))
        except KeyboardInterrupt:
            print("\nInterrupted: shutting down CV publisher")
            summary = publisher.summary()
            summary["interrupted"] = True
        except Exception as exc:
            print(f"CV publisher failed: {exc}")
            return 1

        evidence = Path("runs/cv_publisher_summary.json")
        evidence.parent.mkdir(parents=True, exist_ok=True)
        evidence.write_text(json.dumps(summary, indent=2, default=str), encoding="utf-8")
        print(json.dumps(summary, indent=2, default=str))
        print(f"Summary written: {evidence}")
        return 0
    finally:
        log.close()


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    if args.command == "run":
        return asyncio.run(_run_mission(args))
    if args.command == "verify":
        return _verify(args)
    if args.command == "metrics":
        return _metrics(args)
    if args.command == "cv-monitor":
        return asyncio.run(_cv_monitor(args))
    if args.command == "cv-server":
        return _cv_server(args)
    if args.command == "cv-review":
        return _cv_review(args)
    if args.command == "cv-publish":
        return _cv_publish(args)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
