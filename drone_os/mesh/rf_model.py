"""Radio-frequency link budget model.

Free-space path loss plus an environment path-loss exponent and shadowing
margin.  Packet success is a smooth function of the link margin; nothing here
claims zero packet loss.  All values are deterministic given distance and
optional shadow loss.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RFConfig:
    frequency_mhz: float = 915.0
    tx_power_dbm: float = 20.0
    tx_gain_dbi: float = 2.0
    rx_gain_dbi: float = 2.0
    rx_sensitivity_dbm: float = -110.0
    path_loss_exponent: float = 2.7
    shadow_sigma_db: float = 3.0
    loss_curve_db: float = 6.0
    max_retries: int = 5

    @classmethod
    def from_mesh_config(cls, cfg) -> "RFConfig":
        return cls(
            frequency_mhz=cfg.frequency_mhz,
            tx_power_dbm=cfg.tx_power_dbm,
            tx_gain_dbi=cfg.tx_gain_dbi,
            rx_gain_dbi=cfg.rx_gain_dbi,
            rx_sensitivity_dbm=cfg.rx_sensitivity_dbm,
            path_loss_exponent=cfg.path_loss_exponent,
            shadow_sigma_db=cfg.shadow_sigma_db,
            loss_curve_db=cfg.loss_curve_db,
            max_retries=cfg.max_retries,
        )

    @property
    def eirp_dbm(self) -> float:
        return self.tx_power_dbm + self.tx_gain_dbi


def free_space_path_loss_db(distance_m: float, frequency_mhz: float) -> float:
    d = max(distance_m, 1.0)
    return 20.0 * math.log10(d) + 20.0 * math.log10(frequency_mhz) - 27.55


def path_loss_db(distance_m: float, cfg: RFConfig, extra_loss_db: float = 0.0) -> float:
    d = max(distance_m, 1.0)
    ref = free_space_path_loss_db(1.0, cfg.frequency_mhz)
    return ref + 10.0 * cfg.path_loss_exponent * math.log10(d) + extra_loss_db


def margin_db(distance_m: float, cfg: RFConfig, extra_loss_db: float = 0.0) -> float:
    """Received power minus receiver sensitivity (positive = usable link)."""
    rx_power = (
        cfg.eirp_dbm
        + cfg.rx_gain_dbi
        - path_loss_db(distance_m, cfg, extra_loss_db)
    )
    return rx_power - cfg.rx_sensitivity_dbm


def success_probability(margin: float, cfg: RFConfig) -> float:
    """Logistic packet success probability, clamped to (0.001, 0.999)."""
    x = margin / max(cfg.loss_curve_db, 0.1)
    # Numerically stable logistic.
    if x >= 0:
        p = 1.0 / (1.0 + math.exp(-x))
    else:
        ex = math.exp(x)
        p = ex / (1.0 + ex)
    return max(0.001, min(0.999, p))


def expected_transmissions(p_success: float, max_retries: int) -> float:
    """ETX for a stop-and-wait link with a bounded number of attempts."""
    p = max(0.001, min(0.999, p_success))
    q = 1.0 - p
    attempts = max_retries + 1
    etx = 0.0
    for k in range(1, attempts + 1):
        etx += k * (q ** (k - 1)) * p
    etx += attempts * (q ** attempts)
    return etx


def max_range_m(cfg: RFConfig, extra_loss_db: float = 0.0) -> float:
    """Distance at which the link margin reaches zero."""
    budget = cfg.eirp_dbm + cfg.rx_gain_dbi - cfg.rx_sensitivity_dbm - extra_loss_db
    ref = free_space_path_loss_db(1.0, cfg.frequency_mhz)
    log_d = (budget - ref) / (10.0 * cfg.path_loss_exponent)
    return 10.0 ** log_d
