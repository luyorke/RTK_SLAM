import math
from pathlib import Path
import numpy as np
import yaml

from rtk_sim_degrader.degrader_core import RtkDegraderCore, enu_to_lla, lla_to_enu


def _load_default_cfg():
    cfg_path = Path(__file__).resolve().parents[4] / "configs" / "sim_degrader_4zone.yaml"
    return yaml.safe_load(cfg_path.read_text(encoding="utf-8"))


def test_zone_a_open_sky_noise_and_lever_arm():
    cfg = _load_default_cfg()
    core = RtkDegraderCore(cfg)
    origin = tuple(cfg["origin_lla"])
    lever = np.array(cfg["lever_arm_base"], dtype=float)

    # Non-zero 15-deg pitch rotation
    pitch = math.radians(15.0)
    R = np.array([
        [math.cos(pitch), 0.0, math.sin(pitch)],
        [0.0, 1.0, 0.0],
        [-math.sin(pitch), 0.0, math.cos(pitch)],
    ])
    pos_base = np.array([5.0, 2.0, 0.45])
    expected_ant_enu = pos_base + R @ lever

    errs_xy = []
    errs_z = []
    for i in range(1000):
        fix = core.step(stamp=float(i) * 0.2, pos_enu=pos_base, rot_matrix=R)
        assert fix is not None
        assert fix.status == 2
        assert fix.zone_name == "zone_a_open_sky"
        enu_back = lla_to_enu((fix.latitude, fix.longitude, fix.altitude), origin)
        err = enu_back - expected_ant_enu
        errs_xy.append(np.linalg.norm(err[:2]))
        errs_z.append(abs(err[2]))

    # Horizontal 1-sigma is 0.008 m + 1 ppm (~0.009 m) -> 2D RMSE ~ sqrt(2)*0.009 ~ 0.0127 m
    rmse_xy = math.sqrt(float(np.mean(np.square(errs_xy))))
    rmse_z = math.sqrt(float(np.mean(np.square(errs_z))))
    assert 0.006 < rmse_xy < 0.018
    assert 0.010 < rmse_z < 0.024


def test_zone_b_spoofed_sustained_nlos():
    cfg = _load_default_cfg()
    core = RtkDegraderCore(cfg)
    origin = tuple(cfg["origin_lla"])
    lever = np.array(cfg["lever_arm_base"], dtype=float)
    R = np.eye(3)

    # Walk through Zone B for 7 seconds (35 samples at 5 Hz)
    spoofed_count = 0
    for i in range(35):
        t = 10.0 + i * 0.2
        pos_base = np.array([20.0 + 0.2 * i, 0.0, 0.45])
        fix = core.step(stamp=t, pos_enu=pos_base, rot_matrix=R)
        assert fix is not None
        assert fix.zone_name == "zone_b_urban_spoofed_nlos"
        # Deceptive STATUS_GBAS_FIX (2) with tiny reported covariance 0.02^2
        assert fix.status == 2
        assert abs(fix.position_covariance[0] - 0.02 ** 2) < 1e-9
        enu_back = lla_to_enu((fix.latitude, fix.longitude, fix.altitude), origin)
        true_ant = pos_base + lever
        offset = np.linalg.norm(enu_back - true_ant)
        assert 4.5 < offset < 5.5
        spoofed_count += 1

    assert spoofed_count == 35


def test_zone_c_complete_denial():
    cfg = _load_default_cfg()
    core = RtkDegraderCore(cfg)
    R = np.eye(3)

    # Inside tunnel -> NO_FIX (status == -1)
    fix_in = core.step(stamp=50.0, pos_enu=np.array([35.0, 20.0, 0.45]), rot_matrix=R)
    assert fix_in is not None
    assert fix_in.zone_name == "zone_c_tunnel_denial"
    assert fix_in.status == -1

    # After exiting tunnel -> back to Open Sky RTK_FIX (status == 2)
    fix_out = core.step(stamp=90.0, pos_enu=np.array([62.0, 20.0, 0.45]), rot_matrix=R)
    assert fix_out is not None
    assert fix_out.zone_name == "zone_a_open_sky"
    assert fix_out.status == 2


def test_quality_transition_profile_keeps_reference_route_unchanged():
    cfg = _load_default_cfg()
    reference = RtkDegraderCore(cfg)
    transition = RtkDegraderCore(cfg, quality_transitions=True)
    for x, status, sigma in [(4, 2, 0.01), (6, 1, 0.35), (8, 0, 2.0), (10, 2, 0.01)]:
        point = np.array([x, 0, 0.35])
        assert reference.step(x, point, np.eye(3)).status == 2
        fix = transition.step(x, point, np.eye(3))
        assert fix.status == status
        assert np.allclose(np.diag(np.reshape(fix.position_covariance, (3, 3)))[:2], sigma ** 2)


def test_recapture_profile_injects_false_fix_only_at_west_exit():
    config = Path(__file__).resolve().parents[4] / "configs" / "sim_degrader_recapture.yaml"
    core = RtkDegraderCore(yaml.safe_load(config.read_text(encoding="utf-8")))
    denied = core.step(10.0, np.array([30.0, 20.0, 0.3]), np.eye(3))
    biased = core.step(20.0, np.array([21.0, 20.0, 0.3]), np.eye(3))
    recovered = core.step(26.0, np.array([14.0, 20.0, 0.3]), np.eye(3))
    assert denied.status == -1
    assert biased.status == recovered.status == 2
    np.testing.assert_allclose(biased.injected_bias_enu, [1.5, 0.0, 0.0])
    np.testing.assert_allclose(recovered.injected_bias_enu, np.zeros(3))
