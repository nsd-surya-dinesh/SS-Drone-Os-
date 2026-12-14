from drone_os.config import SafetyConfig
from drone_os.core.models import PoI, Vec3
from drone_os.swarm.task_allocator import TaskAllocator
from tests.support import make_fleet


def add_poi(fleet, pid: str, pos, priority=5, urgent=False):
    poi = PoI(id=pid, location=fleet.origin, priority=priority, urgent=urgent)
    fleet.add_poi(poi)
    fleet.poi_positions[pid] = pos
    return poi


def allocator(fleet) -> TaskAllocator:
    return TaskAllocator(
        SafetyConfig(battery_reserve_fraction=fleet.uav("uav-1").spec.reserve_fraction)
    )


def test_assigns_multiple_uavs_to_multiple_pois():
    fleet = make_fleet(2)
    add_poi(fleet, "p1", Vec3(300, 0, 0))
    add_poi(fleet, "p2", Vec3(500, 0, 0))
    result = allocator(fleet).allocate(fleet, fleet.pois, ["p1", "p2"], {}, set(), 0.0)
    assert len(result.assignments) == 2
    assert {a.poi_id for a in result.assignments.values()} == {"p1", "p2"}
    assert not result.unassigned


def test_low_battery_uav_is_not_available():
    fleet = make_fleet(2)
    add_poi(fleet, "p1", Vec3(300, 0, 0))
    add_poi(fleet, "p2", Vec3(500, 0, 0))
    fleet.uav("uav-2").battery.remaining_wh = 10.0
    result = allocator(fleet).allocate(fleet, fleet.pois, ["p1", "p2"], {}, set(), 0.0)
    assert len(result.assignments) == 1
    assert len(result.unassigned) == 1


def test_urgent_poi_preempts_lower_priority_task():
    fleet = make_fleet(1)
    add_poi(fleet, "p1", Vec3(300, 0, 0), priority=3)
    add_poi(fleet, "p2", Vec3(600, 0, 0), priority=10, urgent=True)
    result = allocator(fleet).allocate(
        fleet, fleet.pois, ["p2"], {"uav-1": "p1"}, set(), 0.0
    )
    assert result.preemptions == [("uav-1", "p1", "p2")]
    assert result.assignments["uav-1"].poi_id == "p2"
    assert "p1" in result.unassigned


def test_non_urgent_poi_does_not_preempt():
    fleet = make_fleet(1)
    add_poi(fleet, "p1", Vec3(300, 0, 0), priority=8)
    add_poi(fleet, "p2", Vec3(600, 0, 0), priority=9, urgent=False)
    result = allocator(fleet).allocate(
        fleet, fleet.pois, ["p2"], {"uav-1": "p1"}, set(), 0.0
    )
    assert not result.preemptions
    assert "p2" in result.unassigned


def test_relay_uavs_are_excluded():
    fleet = make_fleet(2)
    add_poi(fleet, "p1", Vec3(300, 0, 0))
    result = allocator(fleet).allocate(fleet, fleet.pois, ["p1"], {}, {"uav-2"}, 0.0)
    assert result.assignments["uav-1"].poi_id == "p1"
