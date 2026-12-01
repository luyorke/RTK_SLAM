"""Deterministic 3D-zone and scripted RTK degradation simulator core."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple
import numpy as np


_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = 2.0 * _WGS84_F - _WGS84_F * _WGS84_F


@dataclass
class SimulatedFix:
    stamp: float
    status: int
    latitude: float
    longitude: float
    altitude: float
    position_covariance: list
    zone_name: str
    injected_bias_enu: np.ndarray


def _lla_to_ecef(lat_deg: float, lon_deg: float, alt: float) -> np.ndarray:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt) * cos_lat * cos_lon
    y = (n + alt) * cos_lat * sin_lon
    z = (n * (1.0 - _WGS84_E2) + alt) * sin_lat
    return np.array([x, y, z], dtype=float)


def enu_to_lla(
    enu: np.ndarray, origin_lla: Tuple[float, float, float]
) -> Tuple[float, float, float]:
    """Convert local ENU (meters) to WGS84 (lat_deg, lon_deg, alt_m)."""
    ref_lat, ref_lon, ref_alt = origin_lla
    ref_ecef = _lla_to_ecef(ref_lat, ref_lon, ref_alt)
    lat0 = math.radians(ref_lat)
    lon0 = math.radians(ref_lon)
    s_lat, c_lat = math.sin(lat0), math.cos(lat0)
    s_lon, c_lon = math.sin(lon0), math.cos(lon0)

    e, n_coord, u = float(enu[0]), float(enu[1]), float(enu[2])
    dx = -s_lon * e - s_lat * c_lon * n_coord + c_lat * c_lon * u
    dy = c_lon * e - s_lat * s_lon * n_coord + c_lat * s_lon * u
    dz = c_lat * n_coord + s_lat * u

    x, y, z = ref_ecef[0] + dx, ref_ecef[1] + dy, ref_ecef[2] + dz
    lon = math.degrees(math.atan2(y, x))
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _WGS84_E2))
    alt = 0.0
    for _ in range(12):
        n_rad = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * math.sin(lat) ** 2)
        alt = p / math.cos(lat) - n_rad
        lat_new = math.atan2(z, p * (1.0 - _WGS84_E2 * n_rad / (n_rad + alt)))
        if abs(lat_new - lat) < 1e-13:
            lat = lat_new
            break
        lat = lat_new
    return math.degrees(lat), lon, alt


def lla_to_enu(
    lla: Tuple[float, float, float], origin_lla: Tuple[float, float, float]
) -> np.ndarray:
    """Convert WGS84 (lat_deg, lon_deg, alt_m) to local ENU (meters)."""
    ref_lat, ref_lon, ref_alt = origin_lla
    ref_ecef = _lla_to_ecef(ref_lat, ref_lon, ref_alt)
    cur_ecef = _lla_to_ecef(lla[0], lla[1], lla[2])
    d = cur_ecef - ref_ecef

    lat0 = math.radians(ref_lat)
    lon0 = math.radians(ref_lon)
    s_lat, c_lat = math.sin(lat0), math.cos(lat0)
    s_lon, c_lon = math.sin(lon0), math.cos(lon0)

    e = -s_lon * d[0] + c_lon * d[1]
    n_coord = -s_lat * c_lon * d[0] - s_lat * s_lon * d[1] + c_lat * d[2]
    u = c_lat * c_lon * d[0] + c_lat * s_lon * d[1] + s_lat * d[2]
    return np.array([e, n_coord, u], dtype=float)


def _in_bounds(pos: np.ndarray, bounds: dict) -> bool:
    bx, by, bz = bounds["x"], bounds["y"], bounds["z"]
    return (
        bx[0] <= pos[0] <= bx[1]
        and by[0] <= pos[1] <= by[1]
        and bz[0] <= pos[2] <= bz[1]
    )


class RtkDegraderCore:
    """Deterministic spatial-zone RTK noise, lever-arm, multipath and denial injector."""

    def __init__(self, config: dict, quality_transitions: bool = False):
        self.config = config
        self.origin_lla: Tuple[float, float, float] = tuple(config["origin_lla"])
        self.lever_arm_base = np.array(config.get("lever_arm_base", [0.0, 0.0, 0.0]), dtype=float)
        self.rng = np.random.default_rng(int(config.get("seed", 42)))
        self.default_zone = config["default_open_sky"]
        self.zones = config.get("zones", [])
        if quality_transitions:
            self.zones = config["quality_transition_zones"] + self.zones

    def _select_zone(self, pos_enu: np.ndarray) -> dict:
        for zone in self.zones:
            if _in_bounds(pos_enu, zone["bounds"]):
                return zone
        return self.default_zone

    def step(
        self, stamp: float, pos_enu: np.ndarray, rot_matrix: np.ndarray
    ) -> Optional[SimulatedFix]:
        pos = np.asarray(pos_enu, dtype=float)
        rot = np.asarray(rot_matrix, dtype=float)
        zone = self._select_zone(pos)
        mode = zone.get("mode", "fix")
        zone_name = zone.get("name", "unknown")

        ant_true_enu = pos + rot @ self.lever_arm_base

        if mode == "no_fix":
            if zone.get("drop_message", False):
                return None
            lat, lon, alt = enu_to_lla(ant_true_enu, self.origin_lla)
            return SimulatedFix(
                stamp=stamp,
                status=int(zone.get("status", -1)),
                latitude=lat,
                longitude=lon,
                altitude=alt,
                position_covariance=[1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 1e6],
                zone_name=zone_name,
                injected_bias_enu=np.zeros(3, dtype=float),
            )

        ppm_m = float(zone.get("ppm_baseline_km", 0.0)) * 1e-3  # 1 ppm per km = 1 mm
        sig_xy = float(zone.get("sigma_xy_m", 0.008)) + ppm_m
        sig_z = float(zone.get("sigma_z_m", 0.015)) + ppm_m
        bias = np.array(zone.get("bias_enu", [0.0, 0.0, 0.0]), dtype=float)

        noise = np.array([
            self.rng.normal(0.0, sig_xy),
            self.rng.normal(0.0, sig_xy),
            self.rng.normal(0.0, sig_z),
        ])
        ant_meas_enu = ant_true_enu + bias + noise
        lat, lon, alt = enu_to_lla(ant_meas_enu, self.origin_lla)

        rep_xy = float(zone.get("reported_sigma_xy_m", sig_xy))
        rep_z = float(zone.get("reported_sigma_z_m", sig_z))
        cov = [
            rep_xy ** 2, 0.0, 0.0,
            0.0, rep_xy ** 2, 0.0,
            0.0, 0.0, rep_z ** 2,
        ]
        return SimulatedFix(
            stamp=stamp,
            status=int(zone.get("status", 2)),
            latitude=lat,
            longitude=lon,
            altitude=alt,
            position_covariance=cov,
            zone_name=zone_name,
            injected_bias_enu=bias,
        )
