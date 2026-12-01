"""Specification of the TODO functions in geometry.py.

These tests FAIL until the TODOs are implemented. Run:
    cd shore_laser_follower && python3 -m pytest test -v
"""
import numpy as np

from shore_laser_follower.geometry import (
    apply_transform, find_interface_index, fit_line_ransac, fit_local_curve,
    interface_target, quaternion_to_matrix)


def synthetic_profile(n_flat=60, n_relief=40, seed=0):
    """Flat slab (z=0, small noise) then bumpy earth."""
    rng = np.random.default_rng(seed)
    s = np.linspace(0.0, 3.0, n_flat + n_relief)
    z = rng.normal(0.0, 0.003, s.size)
    z[n_flat:] += 0.05 + 0.05 * np.sin(20 * s[n_flat:])
    return s, z, n_flat


# ---- ready -----------------------------------------------------------------
def test_identity_transform():
    m = np.eye(4)
    m[:3, :3] = quaternion_to_matrix(0, 0, 0, 1)
    m[:3, 3] = (1, 2, 3)
    assert np.allclose(apply_transform(m, [[0, 0, 0]]), [[1, 2, 3]])


# ---- TODO ------------------------------------------------------------------
def test_ransac_separates_flat_from_relief():
    s, z, n_flat = synthetic_profile()
    inliers, line = fit_line_ransac(s, z, threshold=0.02, rng=np.random.default_rng(1))
    assert inliers is not None
    assert inliers[:n_flat].mean() > 0.95
    a, b = line
    assert abs(a) < 0.01 and abs(b) < 0.01


def test_interface_is_end_of_first_run():
    mask = np.array([True] * 30 + [False] * 10 + [True] * 3 + [False] * 5)
    # isolated flat patch at 40-42 must NOT be taken as the interface
    assert find_interface_index(mask, min_run=5) == 29


def test_interface_none_when_no_flat_run():
    assert find_interface_index(np.zeros(20, dtype=bool), min_run=5) is None


def test_local_line_fit():
    x = np.linspace(-1, 1, 20)
    pts = np.column_stack([x, 2.0 + 0.1 * x])
    coeffs = fit_local_curve(pts, degree=1)
    assert np.isclose(interface_target(coeffs, 0.5), 2.05)


def test_interface_none_when_slab_fills_scan():
    assert find_interface_index(np.ones(20, dtype=bool), min_run=5) is None


def test_interface_tolerates_isolated_outlier_in_slab():
    mask = np.array([True] * 10 + [False] + [True] * 10 + [False] * 10)
    assert find_interface_index(mask, min_run=5) == 20


def test_height_grid_max_and_roundtrip():
    from shore_laser_follower.geometry import HeightGrid
    g = HeightGrid(0.1)
    g.insert([[0.05, 0.05, 0.0], [0.06, 0.04, 0.2], [1.0, 1.0, 0.5]])
    assert np.isclose(g.max_height(0.05, 0.05, 0.1), 0.2)   # max kept per cell
    assert g.max_height(5.0, 5.0, 0.3) is None              # unseen area
    assert np.isclose(g.max_height(0.5, 0.5, 0.8), 0.5)     # obstacle in radius
    g2 = HeightGrid.from_array(g.as_array(), 0.1)
    assert g2.cells == g.cells


def test_slab_color_mask():
    from shore_laser_follower.geometry import slab_color_mask
    rgb = np.array([[192, 172, 156], [126, 108, 93], [219, 196, 180],   # slabs (sim)
                    [90, 160, 60], [120, 85, 40]])                      # grass, brown earth
    assert slab_color_mask(rgb).tolist() == [True, True, True, False, False]
