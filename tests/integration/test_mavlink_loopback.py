"""Loopback MAVLink test: a fake autopilot exercises real message ingestion.

No SITL binary is needed: pymavlink speaks MAVLink over TCP to the HAL, so the
telemetry conversion and setpoint packing are validated on the wire.
"""

import asyncio
import math
import socket
from typing import Any, Callable, Optional

import pytest

pymavlink = pytest.importorskip("pymavlink")

from pymavlink import mavutil

from drone_os.config import AppConfig, BackendConfig, FleetConfig, MavlinkConfig, SafetyConfig
from drone_os.core.geo import enu_to_geodetic
from drone_os.core.models import CommandKind, FlightCommand, PoseSetpoint, Vec3
from drone_os.hal.mavlink import ArduPilotHAL, POSITION_TARGET_TYPEMASK, PX4HAL
from tests.support import ORIGIN, make_spec, operator_auth


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def make_app(port: int, allow_arming: bool = True) -> AppConfig:
    return AppConfig(
        backend=BackendConfig(
            type="ardupilot",
            mavlink=MavlinkConfig(
                connection=f"tcp:127.0.0.1:{port}",
                sitl=True,
                allow_arming=allow_arming,
                source_system=250,
            ),
        ),
        fleet=FleetConfig(base=ORIGIN, uavs=[make_spec("uav-1")]),
        safety=SafetyConfig(),
    )


def armed_heartbeat(fake, armed: bool = True) -> None:
    base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    if armed:
        base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    fake.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_QUADROTOR,
        mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode,
        4,  # GUIDED (ArduCopter)
        mavutil.mavlink.MAV_STATE_ACTIVE,
    )


async def reader(fake, stop: asyncio.Event, captured: list[Any]) -> None:
    """Accept the TCP peer and capture everything the HAL sends."""
    while not stop.is_set():
        msg = fake.recv_match(blocking=False)
        if msg is not None:
            captured.append(msg)
        await asyncio.sleep(0.005)


async def wait_for(
    captured: list[Any],
    mtype: str,
    timeout_s: float = 3.0,
    predicate: Optional[Callable[[Any], bool]] = None,
) -> Optional[Any]:
    loop = asyncio.get_event_loop()
    deadline = loop.time() + timeout_s
    while loop.time() < deadline:
        for msg in list(captured):
            if msg.get_type() == mtype and (predicate is None or predicate(msg)):
                return msg
        await asyncio.sleep(0.02)
    return None


def test_mavlink_telemetry_and_setpoint_roundtrip():
    port = free_port()
    app = make_app(port)
    hal = ArduPilotHAL(app, ORIGIN, {"uav-1": Vec3(15, 0, 0)})
    fake = mavutil.mavlink_connection(
        f"tcpin:127.0.0.1:{port}", source_system=1, source_component=1
    )
    stop = asyncio.Event()
    captured: list[Any] = []
    state = {"armed": False}

    async def beat() -> None:
        while not stop.is_set():
            armed_heartbeat(fake, state["armed"])
            await asyncio.sleep(0.05)

    async def flow() -> None:
        beat_task = asyncio.create_task(beat())
        read_task = asyncio.create_task(reader(fake, stop, captured))
        try:
            await asyncio.wait_for(hal.connect(), timeout=10)
            await asyncio.sleep(0.2)
            await hal.advance(0.2, 10.0)

            target_enu = Vec3(100, 50, 30)
            geo = enu_to_geodetic(target_enu, ORIGIN)
            fake.mav.global_position_int_send(
                0, int(geo.lat * 1e7), int(geo.lon * 1e7), int(geo.alt_msl * 1000),
                30_000, 100, 200, -50, 9000,
            )
            fake.mav.gps_raw_int_send(
                0, 3, int(geo.lat * 1e7), int(geo.lon * 1e7), int(geo.alt_msl * 1000),
                100, 100, 0, 0, 12,
            )
            fake.mav.battery_status_send(
                0, 0, 0, 250, [22200] + [65535] * 9, -1, -1, -1, 80
            )
            fake.mav.attitude_send(0, 0, 0, math.radians(90), 0, 0, 0)
            fake.mav.vfr_hud_send(5.0, 6.0, 90, 20, 45.0, 0.5)
            fake.mav.extended_sys_state_send(
                0, mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
            )

            frames = []
            for _ in range(100):
                await asyncio.sleep(0.02)
                frames = await hal.collect_telemetry()
                if frames:
                    break
            assert frames, "telemetry was not ingested"
            frame = frames[0]
            assert frame.position.distance_to(target_enu) < 1.5
            assert frame.battery_pct == pytest.approx(80)
            assert frame.battery_remaining_wh == pytest.approx(240)
            assert frame.gps_valid
            assert frame.satellites == 12
            assert frame.heading_deg == pytest.approx(90, abs=1)
            assert not frame.armed
            assert frame.source_timestamp_s is not None

            for _ in range(50):
                await asyncio.sleep(0.02)
                await hal.collect_telemetry()
                if (
                    hal.vehicle_info()["uav-1"]["landed_state"]
                    == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
                ):
                    break
            info = hal.vehicle_info()["uav-1"]
            assert info["system_id"] == 1
            assert info["landed_state"] == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
            assert info["source_timestamp_s"] is not None

            # ARM while disarmed: the command must reach the wire.
            arm = FlightCommand(
                "arm-1", "uav-1", CommandKind.ARM, 10.0, 15.0, operator_auth(10.0),
                speed_mps=0.0,
            )
            ack = await hal.send_command(arm)
            assert ack.accepted, ack.reason
            cmd = await wait_for(
                captured,
                "COMMAND_LONG",
                predicate=lambda m: m.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            )
            assert cmd is not None
            assert cmd.param1 == 1.0

            # The vehicle reports armed; now a setpoint can be transmitted.
            state["armed"] = True
            await asyncio.sleep(0.2)
            await hal.collect_telemetry()
            setpoint = PoseSetpoint(
                "uav-1", Vec3(115, 50, 30), 10.0, 10.0, 15.0, operator_auth(10.0)
            )
            ack = await hal.send_setpoint(setpoint)
            assert ack.accepted, ack.reason
            msg = await wait_for(captured, "SET_POSITION_TARGET_LOCAL_NED")
            assert msg is not None
            # home is (15,0,0): delta ENU = (100, 50, 30) -> NED (50, 100, -30)
            assert msg.x == pytest.approx(50)
            assert msg.y == pytest.approx(100)
            assert msg.z == pytest.approx(-30)
            assert msg.type_mask == POSITION_TARGET_TYPEMASK
            assert msg.coordinate_frame == mavutil.mavlink.MAV_FRAME_LOCAL_NED
        finally:
            stop.set()
            for task in (beat_task, read_task):
                task.cancel()
            await asyncio.gather(beat_task, read_task, return_exceptions=True)
            await hal.disconnect()
            fake.close()

    asyncio.run(flow())


def test_mavlink_refuses_arming_when_disabled():
    port = free_port()
    app = make_app(port, allow_arming=False)
    hal = ArduPilotHAL(app, ORIGIN, {"uav-1": Vec3()})
    fake = mavutil.mavlink_connection(
        f"tcpin:127.0.0.1:{port}", source_system=1, source_component=1
    )
    stop = asyncio.Event()
    captured: list[Any] = []

    async def beat() -> None:
        while not stop.is_set():
            armed_heartbeat(fake)
            await asyncio.sleep(0.05)

    async def flow() -> None:
        beat_task = asyncio.create_task(beat())
        read_task = asyncio.create_task(reader(fake, stop, captured))
        try:
            await asyncio.wait_for(hal.connect(), timeout=10)
            arm = FlightCommand(
                "arm-1", "uav-1", CommandKind.ARM, 1.0, 5.0, operator_auth(1.0),
                speed_mps=0.0,
            )
            ack = await hal.send_command(arm)
            assert not ack.accepted
            assert "arming disabled" in ack.reason
            assert await wait_for(
                captured,
                "COMMAND_LONG",
                timeout_s=0.3,
                predicate=lambda m: m.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            ) is None
        finally:
            stop.set()
            for task in (beat_task, read_task):
                task.cancel()
            await asyncio.gather(beat_task, read_task, return_exceptions=True)
            await hal.disconnect()
            fake.close()

    asyncio.run(flow())

def test_mavlink_connect_requires_a_real_heartbeat():
    port = free_port()
    app = make_app(port)
    app.backend.mavlink.heartbeat_timeout_s = 1.0
    hal = ArduPilotHAL(app, ORIGIN, {"uav-1": Vec3()})
    # A listening socket alone must not count as a connection.
    server = mavutil.mavlink_connection(
        f"tcpin:127.0.0.1:{port}", source_system=1, source_component=1
    )
    try:
        with pytest.raises(RuntimeError, match="no MAVLink vehicle connected"):
            asyncio.run(asyncio.wait_for(hal.connect(), timeout=10))
    finally:
        server.close()

def test_mavlink_reconnects_after_connection_loss():
    port = free_port()
    app = make_app(port)
    app.backend.mavlink.heartbeat_timeout_s = 1.0
    hal = ArduPilotHAL(app, ORIGIN, {"uav-1": Vec3()})

    async def start_fake():
        fake = mavutil.mavlink_connection(
            f"tcpin:127.0.0.1:{port}", source_system=1, source_component=1
        )
        stop = asyncio.Event()
        captured: list[Any] = []

        async def beat() -> None:
            while not stop.is_set():
                armed_heartbeat(fake, False)
                await asyncio.sleep(0.05)

        tasks = [asyncio.create_task(beat()), asyncio.create_task(reader(fake, stop, captured))]
        return fake, stop, tasks

    async def flow() -> None:
        fake, stop, tasks = await start_fake()
        try:
            await asyncio.wait_for(hal.connect(), timeout=10)
            fake.mav.global_position_int_send(
                0, int(ORIGIN.lat * 1e7), int(ORIGIN.lon * 1e7),
                int(ORIGIN.alt_msl * 1000), 0, 0, 0, 0, 0,
            )
            await asyncio.sleep(0.1)
            await hal.advance(1.0, 2.0)
            assert await hal.collect_telemetry()
        finally:
            stop.set()
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            fake.close()

        # Link is gone: past the heartbeat timeout the HAL drops it.
        await hal.advance(1.0, 10.0)
        await hal.collect_telemetry()

        fake2, stop2, tasks2 = await start_fake()
        try:
            fake2.mav.global_position_int_send(
                0, int(ORIGIN.lat * 1e7), int(ORIGIN.lon * 1e7),
                int(ORIGIN.alt_msl * 1000), 0, 0, 0, 0, 0,
            )
            frames = []
            for i in range(15):
                await hal.advance(1.0, 11.0 + i)
                frames = await hal.collect_telemetry()
                if frames:
                    break
                await asyncio.sleep(0.1)
            assert hal.vehicle_info()["uav-1"]["reconnects"] >= 1
            assert frames, "no telemetry after reconnection"
        finally:
            stop2.set()
            for task in tasks2:
                task.cancel()
            await asyncio.gather(*tasks2, return_exceptions=True)
            fake2.close()
            await hal.disconnect()

    asyncio.run(flow())

def test_px4_requests_offboard_only_after_setpoint_stream():
    port = free_port()
    app = make_app(port)
    app.backend.type = "px4"
    hal = PX4HAL(app, ORIGIN, {"uav-1": Vec3()})
    assert hal.setpoint_refresh_s == pytest.approx(0.1)

    fake = mavutil.mavlink_connection(
        f"tcpin:127.0.0.1:{port}", source_system=1, source_component=1
    )
    stop = asyncio.Event()
    captured: list[Any] = []
    state = {"armed": False}

    async def beat() -> None:
        while not stop.is_set():
            base = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if state["armed"]:
                base |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            fake.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_PX4,
                base,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )
            await asyncio.sleep(0.05)

    async def capture() -> None:
        while not stop.is_set():
            msg = fake.recv_match(blocking=False)
            if msg is not None:
                captured.append(msg)
                if (
                    msg.get_type() == "COMMAND_LONG"
                    and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
                    and msg.param1 == 1
                ):
                    state["armed"] = True
            await asyncio.sleep(0.005)

    def offboard_requests():
        return [
            m
            for m in captured
            if m.get_type() == "COMMAND_LONG"
            and m.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE
            and int(m.param2) == 6  # PX4 main mode OFFBOARD
        ]

    async def flow() -> None:
        beat_task = asyncio.create_task(beat())
        capture_task = asyncio.create_task(capture())
        try:
            await asyncio.wait_for(hal.connect(), timeout=10)
            fake.mav.global_position_int_send(
                0, int(ORIGIN.lat * 1e7), int(ORIGIN.lon * 1e7),
                int(ORIGIN.alt_msl * 1000), 0, 0, 0, 0, 0,
            )
            await asyncio.sleep(0.2)
            await hal.advance(1.0, 5.0)
            assert await hal.collect_telemetry()

            arm = FlightCommand(
                "arm-px4", "uav-1", CommandKind.ARM, 5.0, 10.0, operator_auth(5.0),
                speed_mps=0.0,
            )
            ack = await hal.send_command(arm)
            assert ack.accepted, ack.reason
            await asyncio.sleep(0.2)
            await hal.collect_telemetry()
            assert not offboard_requests(), "OFFBOARD must not be requested at ARM time"

            now = 5.0
            for _ in range(8):
                now += 0.4
                await hal.advance(0.4, now)
                sp = PoseSetpoint(
                    "uav-1", Vec3(50, 0, 30), 8.0, now, now + 2.0, operator_auth(now)
                )
                assert (await hal.send_setpoint(sp)).accepted
                await asyncio.sleep(0.02)
            assert offboard_requests(), "OFFBOARD should be requested after the warmup stream"
            setpoints = [m for m in captured if m.get_type() == "SET_POSITION_TARGET_LOCAL_NED"]
            assert setpoints
            assert setpoints[-1].z == pytest.approx(-30)
            assert setpoints[-1].x == pytest.approx(0)
            assert setpoints[-1].y == pytest.approx(50)
        finally:
            stop.set()
            for task in (beat_task, capture_task):
                task.cancel()
            await asyncio.gather(beat_task, capture_task, return_exceptions=True)
            await hal.disconnect()
            fake.close()

    asyncio.run(flow())
