"""Raw PX4 SITL MAVLink query (no SS Drone OS) to discover home and firmware."""

from __future__ import annotations

import time

from pymavlink import mavutil

conn = mavutil.mavlink_connection("udpin:127.0.0.1:14540")
hb = conn.wait_heartbeat(timeout=30)
print("heartbeat:", hb)
print("target system/component:", conn.target_system, conn.target_component)

wanted = {
    "GLOBAL_POSITION_INT",
    "HOME_POSITION",
    "GPS_RAW_INT",
    "EXTENDED_SYS_STATE",
    "AUTOPILOT_VERSION",
    "STATUSTEXT",
    "ATTITUDE",
    "SYS_STATUS",
}
seen: dict[str, object] = {}
conn.mav.command_long_send(
    conn.target_system,
    conn.target_component,
    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
    0,
    148.0, 0, 0, 0, 0, 0, 0,
)
deadline = time.time() + 20
while time.time() < deadline and not wanted.issubset(seen):
    msg = conn.recv_match(blocking=True, timeout=1)
    if msg is None:
        continue
    kind = msg.get_type()
    if kind in wanted and kind not in seen:
        seen[kind] = msg
        print(kind, ":", msg)
for kind in sorted(wanted - set(seen)):
    print("MISSING:", kind)
conn.close()
