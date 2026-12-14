"""Count PX4 HEARTBEATs on the onboard MAVLink link, with and without a GCS heartbeat."""

from __future__ import annotations

import time

from pymavlink import mavutil

conn = mavutil.mavlink_connection("udpin:127.0.0.1:14540")
first = conn.wait_heartbeat(timeout=20)
print("first heartbeat:", first)


def count_for(seconds: float, send_gcs_heartbeat: bool) -> int:
    count = 0
    deadline = time.time() + seconds
    last_send = 0.0
    while time.time() < deadline:
        if send_gcs_heartbeat and time.time() - last_send > 1.0:
            conn.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                0,
            )
            last_send = time.time()
        msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg is not None:
            count += 1
            print(
                f"  hb at {time.time():.1f} armed={bool(msg.base_mode & 128)} "
                f"mode={msg.custom_mode} send_gcs={send_gcs_heartbeat}"
            )
    return count


quiet = count_for(10, send_gcs_heartbeat=False)
prompted = count_for(10, send_gcs_heartbeat=True)
print(f"heartbeats without GCS heartbeat: {quiet}")
print(f"heartbeats with GCS heartbeat:    {prompted}")
conn.close()
