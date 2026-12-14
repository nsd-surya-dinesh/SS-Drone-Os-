from drone_os.core.models import Vec3
from drone_os.mesh.relay_manager import RelayManager
from drone_os.mesh.rf_model import RFConfig


def rf() -> RFConfig:
    return RFConfig(
        rx_sensitivity_dbm=-95,
        path_loss_exponent=3.0,
        shadow_sigma_db=0.0,
        loss_curve_db=2.0,
    )


def scenario():
    base = Vec3(0, 0, 10)
    positions = {
        "base": base,
        "relay-1": Vec3(50, 0, 50),
        "relay-2": Vec3(-50, 0, 50),
        "scout-1": Vec3(1400, 0, 20),
    }
    mgr = RelayManager(
        ["relay-1", "relay-2"],
        rf(),
        base,
        seed=3,
        handoff_margin_db=2.0,
        settle_time_s=5.0,
    )
    return mgr, positions


def test_two_phase_handoff_commits_and_records_recovery():
    mgr, positions = scenario()
    decisions = mgr.update(positions, set(positions), 0.0)
    assert mgr.handoff is not None
    assert mgr.handoff.phase == "prepare"
    assert any(d.action == "goto" for d in decisions)
    chosen = mgr.handoff.relay_id
    backup = mgr.handoff.backup_relay_id
    assert backup is not None

    # Fly the chosen relay to its bridge point.
    positions[chosen] = mgr.handoff.target
    decisions = mgr.update(positions, set(positions), 10.0)
    assert mgr.handoff is not None
    assert mgr.handoff.phase == "commit"
    assert any(d.action == "release" and d.relay_id == backup for d in decisions)
    assert mgr.recovery_times_s and mgr.recovery_times_s[0] == 10.0

    mgr.update(positions, set(positions), 16.0)
    assert mgr.handoff is None


def test_handoff_replaces_failed_incoming_relay():
    mgr, positions = scenario()
    mgr.update(positions, set(positions), 0.0)
    assert mgr.handoff is not None
    first = mgr.handoff.relay_id
    started = mgr.handoff.disconnected_at_s
    healthy = set(positions) - {first}
    decisions = mgr.update(positions, healthy, 5.0)
    assert mgr.handoff is not None
    assert mgr.handoff.relay_id != first
    assert mgr.handoff.disconnected_at_s == started
    assert any(d.action == "goto" for d in decisions)


def test_handoff_cancelled_when_connectivity_heals():
    mgr, positions = scenario()
    mgr.update(positions, set(positions), 0.0)
    assert mgr.handoff is not None
    positions["scout-1"] = Vec3(100, 0, 20)  # scout comes back close to base
    decisions = mgr.update(positions, set(positions), 5.0)
    assert mgr.handoff is None
    assert any(d.action == "release" for d in decisions)
