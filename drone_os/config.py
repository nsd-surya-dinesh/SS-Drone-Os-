"""Configuration loading and validation.

All configuration is declarative YAML validated by Pydantic.  Two files are
merged: the operating configuration (backend, fleet, safety, mesh defaults) and
the scenario (mission, points of interest, hazards, events).  Scenario values
take precedence for mission-specific limits.
"""

from __future__ import annotations

from pathlib import Path
from typing import Literal, Optional

import yaml
from pydantic import BaseModel, ConfigDict, Field

from .core.models import GeoPoint, MissionSpec, UAVSpec


class MavlinkConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    connection: str = "udp:127.0.0.1:14550"
    connections: dict[str, str] = Field(default_factory=dict)
    sitl: bool = True
    allow_arming: bool = False
    heartbeat_timeout_s: float = Field(default=5.0, gt=0)
    source_system: int = 255


class BackendConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    type: Literal["simulation", "ardupilot", "px4"] = "simulation"
    seed: int = 42
    dt_s: float = Field(default=1.0, gt=0)
    position_noise_m: float = Field(default=0.0, ge=0)
    mavlink: MavlinkConfig = Field(default_factory=MavlinkConfig)


class FleetConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    base: Optional[GeoPoint] = None
    pad_spacing_m: float = Field(default=8.0, gt=0)
    uavs: list[UAVSpec] = Field(default_factory=list)


class SafetyConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    max_altitude_m: float = 120.0
    min_altitude_m: float = 2.0
    min_separation_m: float = 12.0
    max_speed_mps: float = 20.0
    battery_reserve_fraction: float = 0.25
    telemetry_stale_s: float = 3.0
    command_ttl_s: float = 3.0
    geofence_radius_m: float = 3000.0
    autonomy_enabled: bool = True
    require_operator_for_arming: bool = True
    allow_emergency_without_operator: bool = True


class MeshConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    frequency_mhz: float = Field(default=915.0, gt=0)
    tx_power_dbm: float = 20.0
    tx_gain_dbi: float = 2.0
    rx_gain_dbi: float = 2.0
    rx_sensitivity_dbm: float = -110.0
    path_loss_exponent: float = Field(default=2.7, gt=1.0)
    shadow_sigma_db: float = Field(default=3.0, ge=0)
    loss_curve_db: float = Field(default=6.0, gt=0)
    max_retries: int = Field(default=5, ge=0, le=10)
    ttl: int = Field(default=8, ge=1)
    store_forward_max_age_s: float = Field(default=60.0, gt=0)
    relay_handoff_margin_db: float = 4.0
    relay_trigger_quality: float = Field(default=0.35, gt=0.0, lt=1.0)


class ObservabilityConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    audit_path: str = "runs/audit.jsonl"
    metrics_path: str = "runs/metrics.json"
    dashboard: bool = True
    dashboard_interval_s: float = 5.0


class AppConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    backend: BackendConfig = Field(default_factory=BackendConfig)
    fleet: FleetConfig = Field(default_factory=FleetConfig)
    safety: SafetyConfig = Field(default_factory=SafetyConfig)
    mesh: MeshConfig = Field(default_factory=MeshConfig)
    observability: ObservabilityConfig = Field(default_factory=ObservabilityConfig)
    mission: Optional[MissionSpec] = None
    hardware_confirmed: bool = False


def _read_yaml(path: Path) -> dict:
    if not path.exists():
        raise FileNotFoundError(f"configuration file not found: {path}")
    with path.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    if not isinstance(data, dict):
        raise ValueError(f"configuration file must contain a mapping: {path}")
    return data


def load_app_config(
    config_path: str | Path, scenario_path: str | Path | None = None
) -> AppConfig:
    """Load and merge the operating config with an optional scenario file."""
    config_data = _read_yaml(Path(config_path))
    scenario_data = _read_yaml(Path(scenario_path)) if scenario_path else {}

    merged = dict(config_data)
    for key in ("backend", "fleet", "safety", "mesh", "observability"):
        section = scenario_data.get(key)
        if isinstance(section, dict):
            base = dict(merged.get(key) or {})
            base.update(section)
            merged[key] = base

    mission_data = scenario_data.get("mission")
    if mission_data is not None:
        merged["mission"] = mission_data
    elif "mission" in config_data:
        merged["mission"] = config_data["mission"]

    if "hardware_confirmed" in scenario_data:
        merged["hardware_confirmed"] = scenario_data["hardware_confirmed"]

    app = AppConfig.model_validate(merged)

    # Scenario mission limits are authoritative for the safety kernel.
    if app.mission is not None:
        app.safety.geofence_radius_m = app.mission.geofence_radius_m
        app.safety.max_altitude_m = app.mission.max_altitude_m
        app.safety.min_separation_m = app.mission.min_separation_m
        # The stricter of mission/fleet reserve fraction wins.
        app.safety.battery_reserve_fraction = max(
            app.safety.battery_reserve_fraction, app.mission.battery_reserve_fraction
        )
        if app.fleet.base is None:
            app.fleet.base = app.mission.base
    if app.fleet.base is None:
        raise ValueError("no base position: set fleet.base or mission.base")
    if not app.fleet.uavs:
        raise ValueError("fleet.uavs must contain at least one UAV")
    ids = [u.id for u in app.fleet.uavs]
    if len(ids) != len(set(ids)):
        raise ValueError("fleet UAV ids must be unique")
    return app
