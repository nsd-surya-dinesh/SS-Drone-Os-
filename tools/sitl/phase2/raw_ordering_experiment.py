"""PX4 ordering experiment B: arm first, then stream, then request OFFBOARD.

Mirrors the order used by the previous HAL implementation so the measured
difference against experiment A (OFFBOARD first) is attributable to ordering.
"""

from __future__ import annotations

import asyncio
import json
import time
from pathlib import Path

from pymavlink import mavutil

EVIDENCE = Path("docs/evidence/phase2/px4")


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    conn = await asyncio.to_thread(mavutil.mavlink_connection, "udpin:127.0.0.1:14540")
    await asyncio.to_thread(conn.wait_heartbeat, 20)
    sysid, compid = conn.target_system, conn.target_component
    events: list[dict] = []
    samples: list[dict] = []
    t0 = time.time()

    def log(kind, **payload):
        events.append({"t_s": round(time.time() - t0, 3), "kind": kind, **payload})

    stop = asyncio.Event()
    count = 0

    async def stream():
        nonlocal count
        while not stop.is_set():
            conn.mav.set_position_target_local_ned_send(
                int((time.time() - t0) * 1000) & 0xFFFFFFFF, sysid, compid,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
                0.0, 20.0, -12.0, 0, 0, 0, 0, 0, 0, 0, 0,
            )
            count += 1
            await asyncio.sleep(0.2)  # ~5 Hz, as in the previous probe loop

    async def receive():
        while not stop.is_set():
            try:
                msg = await asyncio.to_thread(conn.recv_match, blocking=False, timeout=0.1)
            except Exception:
                await asyncio.sleep(0.05)
                continue
            if msg is None:
                await asyncio.sleep(0.01)
                continue
            k = msg.get_type()
            if k == "HEARTBEAT":
                log("heartbeat", main=(msg.custom_mode >> 16) & 0xFF,
                    mode_name=mavutil.mode_string_v10(msg),
                    armed=bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
            elif k == "COMMAND_ACK":
                log("ack", command=msg.command, result=msg.result)
            elif k == "STATUSTEXT":
                log("text", text=str(msg.text))
            elif k == "GLOBAL_POSITION_INT":
                samples.append({"t_s": round(time.time() - t0, 3),
                                "alt_m": msg.relative_alt / 1000.0})

    rx = asyncio.create_task(receive())
    try:
        await asyncio.sleep(2)
        conn.mav.command_long_send(
            sysid, compid, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0, 0, 0, 0, 0, 0, 0,
        )
        log("arm_requested")
        await asyncio.sleep(4)
        tx = asyncio.create_task(stream())
        await asyncio.sleep(2)
        conn.set_mode("OFFBOARD")
        log("offboard_requested", setpoints_before_request=count)
        await asyncio.sleep(25)
        log("done", setpoints=count)
        tx.cancel()
        await asyncio.gather(tx, return_exceptions=True)
    finally:
        stop.set()
        await asyncio.gather(rx, return_exceptions=True)
        conn.close()

    report = {
        "setpoints": count,
        "alt_min": min((s["alt_m"] for s in samples), default=None),
        "alt_max": max((s["alt_m"] for s in samples), default=None),
        "events": events,
    }
    (EVIDENCE / "raw_ordering_experiment.json").write_text(
        json.dumps(report, indent=2), encoding="utf-8"
    )
    print(json.dumps({k: report[k] for k in ("setpoints", "alt_min", "alt_max")}, indent=2))
    for e in events:
        if e["kind"] in ("arm_requested", "offboard_requested", "ack", "text"):
            print(e)
    modes = [(e["t_s"], e.get("main"), e.get("mode_name"), e.get("armed"))
             for e in events if e["kind"] == "heartbeat"]
    print("transitions:", [m for i, m in enumerate(modes) if i == 0 or m[1:] != modes[i-1][1:]])
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
