"""Raw PX4 OFFBOARD experiment, independent of SS Drone OS.

Streams 10 Hz SET_POSITION_TARGET_LOCAL_NED setpoints to a live PX4 SITL,
records PX4's actual navigation mode from HEARTBEAT custom_mode, COMMAND_ACKs,
STATUSTEXTs and measured relative altitude.  Purpose: isolate whether OFFBOARD
failure originates in PX4 or in the controller.
"""

from __future__ import annotations

import asyncio
import json
import time
from pathlib import Path

from pymavlink import mavutil

EVIDENCE = Path("docs/evidence/phase2/px4")


def decode_main_mode(custom_mode: int) -> int:
    return (custom_mode >> 16) & 0xFF


async def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    conn = await asyncio.to_thread(
        mavutil.mavlink_connection, "udpin:127.0.0.1:14540"
    )
    hb = await asyncio.to_thread(conn.wait_heartbeat, 20)
    if hb is None:
        raise RuntimeError("no heartbeat")
    sysid, compid = conn.target_system, conn.target_component
    events: list[dict] = []
    samples: list[dict] = []
    t0 = time.time()

    def log(kind: str, **payload) -> None:
        events.append({"t_s": round(time.time() - t0, 3), "kind": kind, **payload})

    log("connected", sysid=sysid, compid=compid, heartbeat=str(hb))

    # 10 Hz setpoint stream task: MAV_FRAME_LOCAL_NED, position-only type mask.
    stop = asyncio.Event()
    setpoint_count = 0

    async def stream() -> None:
        nonlocal setpoint_count
        while not stop.is_set():
            now_ms = int((time.time() - t0) * 1000) & 0xFFFFFFFF
            conn.mav.set_position_target_local_ned_send(
                now_ms, sysid, compid,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111111000,
                0.0, 20.0, -12.0,  # N=0, E=20, D=-12 (climb 12 m)
                0, 0, 0, 0, 0, 0, 0, 0,
            )
            setpoint_count += 1
            await asyncio.sleep(0.1)

    async def receive() -> None:
        while not stop.is_set():
            try:
                msg = await asyncio.to_thread(conn.recv_match, blocking=False, timeout=0.1)
            except Exception:
                await asyncio.sleep(0.05)
                continue
            if msg is None:
                await asyncio.sleep(0.01)
                continue
            kind = msg.get_type()
            if kind == "HEARTBEAT":
                main = decode_main_mode(msg.custom_mode)
                log(
                    "heartbeat",
                    main_mode=main,
                    custom_mode=msg.custom_mode,
                    armed=bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
                )
            elif kind == "COMMAND_ACK":
                log("command_ack", command=msg.command, result=msg.result)
            elif kind == "STATUSTEXT":
                log("statustext", text=str(msg.text))
            elif kind == "GLOBAL_POSITION_INT":
                samples.append(
                    {
                        "t_s": round(time.time() - t0, 3),
                        "relative_alt_m": msg.relative_alt / 1000.0,
                        "lat": msg.lat / 1e7,
                        "lon": msg.lon / 1e7,
                    }
                )
            elif kind == "EXTENDED_SYS_STATE":
                log("extended_sys_state", landed_state=msg.landed_state)

    rx = asyncio.create_task(receive())
    tx = asyncio.create_task(stream())
    try:
        await asyncio.sleep(3)
        log("setpoints_started_before_mode", count=setpoint_count)

        # Request OFFBOARD while streaming.
        conn.mav.command_long_send(
            sysid, compid, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            29.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0,  # PX4 OFFBOARD (29, 6, 0)
        )
        log("offboard_requested")
        await asyncio.sleep(5)

        conn.mav.command_long_send(
            sysid, compid, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        )
        log("arm_requested")
        await asyncio.sleep(25)
        log("setpoints_streamed", count=setpoint_count)

        conn.mav.command_long_send(
            sysid, compid, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            29.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0,  # PX4 RTL (29, 3, 0)
        )
        log("rtl_requested")
        await asyncio.sleep(10)
    finally:
        stop.set()
        await asyncio.gather(rx, tx, return_exceptions=True)
        conn.close()

    report = {
        "setpoint_count": setpoint_count,
        "events": events,
        "altitude_samples": samples[::20],
        "altitude_min": min((s["relative_alt_m"] for s in samples), default=None),
        "altitude_max": max((s["relative_alt_m"] for s in samples), default=None),
        "sample_count": len(samples),
    }
    (EVIDENCE / "raw_offboard_experiment.json").write_text(
        json.dumps(report, indent=2), encoding="utf-8"
    )
    print(
        json.dumps(
            {
                k: report[k]
                for k in ("setpoint_count", "altitude_min", "altitude_max", "sample_count")
            },
            indent=2,
        )
    )
    for e in events:
        if e["kind"] in ("offboard_requested", "arm_requested", "rtl_requested", "command_ack", "statustext"):
            print(e)
    modes = [(e["t_s"], e.get("main_mode"), e.get("armed")) for e in events if e["kind"] == "heartbeat"]
    print("mode transitions:", [m for i, m in enumerate(modes) if i == 0 or m[1:] != modes[i - 1][1:]])
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
