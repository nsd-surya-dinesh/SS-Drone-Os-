from drone_os.config import SafetyConfig
from drone_os.core.models import HazardKind, HazardZone, Vec3
from drone_os.swarm.path_deconflict import PathPlanner, _sample_polyline
from tests.support import ORIGIN, make_fleet


def make_planner(fleet, **limits) -> PathPlanner:
    cfg = SafetyConfig(
        geofence_radius_m=fleet.geofence_radius_m,
        max_altitude_m=fleet.max_altitude_m,
        min_separation_m=fleet.min_separation_m,
        **limits,
    )
    return PathPlanner(fleet, cfg, base_alt_m=30, stagger_m=15, hazard_margin_m=10)


def add_hazard(fleet, hid: str, center: Vec3, radius: float = 100):
    hazard = HazardZone(
        id=hid,
        kind=HazardKind.NO_FLY,
        center=ORIGIN,
        radius_m=radius,
        floor_m=0,
        ceiling_m=120,
    )
    fleet.add_hazard(hazard)
    fleet.hazard_centers[hid] = center
    return hazard


def test_altitude_layers_are_staggered():
    fleet = make_fleet(3)
    planner = make_planner(fleet)
    alts = [planner.cruise_altitude(uid) for uid in ("uav-1", "uav-2", "uav-3")]
    assert alts == [30.0, 45.0, 60.0]


def test_path_detours_around_no_fly_zone():
    fleet = make_fleet(1)
    add_hazard(fleet, "nfz", Vec3(300, 0, 0), radius=100)
    planner = make_planner(fleet)
    planned = planner.plan(fleet.uav("uav-1"), Vec3(600, 0, 0))
    assert planned.waypoints
    samples = _sample_polyline(planned.waypoints)
    for sample in samples:
        assert sample.horizontal_distance_to(Vec3(300, 0, 0)) > 100 - 1e-6, sample


def test_geofence_clamps_goal():
    fleet = make_fleet(1, geofence_radius_m=1000)
    planner = make_planner(fleet)
    planned = planner.plan(fleet.uav("uav-1"), Vec3(5000, 0, 0))
    last = planned.waypoints[-1]
    assert last.horizontal_norm() <= 1000


def test_conflict_forces_higher_layer():
    fleet = make_fleet(2)
    planner = make_planner(fleet)
    ghost_path = [Vec3(0, 0, 45), Vec3(600, 0, 45)]
    planned = planner.plan(
        fleet.uav("uav-2"),
        Vec3(600, 0, 0),
        other_paths={"ghost": ghost_path},
    )
    assert planned.cruise_alt_m >= 60
    assert planned.conflicts_resolved


def test_path_length_positive():
    fleet = make_fleet(1)
    planner = make_planner(fleet)
    planned = planner.plan(fleet.uav("uav-1"), Vec3(600, 300, 0))
    assert planned.length_m > 600
    assert planned.waypoints[0].z >= 30
