import asyncio
from unittest.mock import AsyncMock

import pytest

from drone_os.config import load_app_config
from drone_os.controller import SwarmController
from drone_os.core.models import MissionStatus

CONFIG = "configs/default.yaml"


def make_controller(tmp_path):
    app = load_app_config(CONFIG)
    return SwarmController(app, audit_path=tmp_path / "audit.jsonl")


def test_hold_is_not_resent_at_setpoint_rate(tmp_path):
    async def flow():
        ctrl = make_controller(tmp_path)
        await ctrl.start()
        uav = sorted(ctrl.fleet.uavs.values(), key=lambda u: u.uav_id)[0]
        ctrl._held = set()
        ctrl._last_hold_s = {}
        mock = AsyncMock()
        ctrl._send_hold = mock

        await ctrl._hold_if_needed(uav, 10.0)
        await ctrl._hold_if_needed(uav, 10.5)
        assert mock.await_count == 1

        await ctrl._hold_if_needed(uav, 12.1)
        assert mock.await_count == 2
        await ctrl.shutdown()

    asyncio.run(flow())


def test_navigation_skipped_after_mission_finalized(tmp_path):
    async def flow():
        ctrl = make_controller(tmp_path)
        await ctrl.start()
        ctrl._finalized = True
        ctrl.mission.status = MissionStatus.COMPLETED
        nav = AsyncMock()
        ctrl._navigate = nav
        await ctrl.tick(1.0, 1.0)
        nav.assert_not_awaited()
        await ctrl.shutdown()

    asyncio.run(flow())


def test_px4_requires_fast_control_tick(tmp_path):
    app = load_app_config(CONFIG)
    app.backend.type = "px4"
    with pytest.raises(ValueError, match="control tick"):
        SwarmController(app, audit_path=tmp_path / "bad.jsonl")
