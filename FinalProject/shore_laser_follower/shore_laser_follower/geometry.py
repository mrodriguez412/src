"""Pure numpy helpers, no ROS: easy to unit test (see test/test_geometry.py).

TF:         transform_to_matrix, apply_transform
Per scan:   fit_line_ransac, find_interface_index
Path fit:   fit_local_curve, interface_target
Height map: HeightGrid (2b)
"""
import numpy as np


# --------------------------------------------------------------------------
# TF helpers (ready)
# --------------------------------------------------------------------------
def quaternion_to_matrix(x, y, z, w):
    """3x3 rotation matrix from a unit quaternion."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_to_matrix(transform):
    """4x4 homogeneous matrix from a geometry_msgs/Transform."""
    t, q = transform.translation, transform.rotation
    m = np.eye(4)
    m[:3, :3] = quaternion_to_matrix(q.x, q.y, q.z, q.w)
    m[:3, 3] = (t.x, t.y, t.z)
    return m


def apply_transform(matrix, points):
    """Apply a 4x4 matrix to an (N, 3) array of points."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    return points @ matrix[:3, :3].T + matrix[:3, 3]


# --------------------------------------------------------------------------
# Per-scan interface detection
# --------------------------------------------------------------------------
def fit_line_ransac(s, z, threshold=0.02, iterations=100, rng=None):
    """Fit z = a*s + b on the laser profile with RANSAC.

    s: (N,) position along the scan line (sorted, truck side first)
    z: (N,) height
    Returns (inlier_mask (N,) bool, (a, b)) or (None, None) if it fails.
    The best model is refitted with least squares on its inliers.
    """
    s = np.asarray(s, dtype=float)
    z = np.asarray(z, dtype=float)
    n = s.size
    if n < 2:
        return None, None
    rng = np.random.default_rng() if rng is None else rng

    best_mask, best_count = None, 0
    for _ in range(int(iterations)):
        i, j = rng.choice(n, size=2, replace=False)
        ds = s[j] - s[i]
        if abs(ds) < 1e-9:
            continue
        a = (z[j] - z[i]) / ds
        b = z[i] - a * s[i]
        # vertical residual is fine: the flat ground is close to horizontal
        mask = np.abs(z - (a * s + b)) < threshold
        count = int(mask.sum())
        if count > best_count:
            best_mask, best_count = mask, count
    if best_mask is None or best_count < 2:
        return None, None

    a, b = np.polyfit(s[best_mask], z[best_mask], 1)
    mask = np.abs(z - (a * s + b)) < threshold
    if mask.sum() < 2:
        return None, None
    return mask, (float(a), float(b))


def find_interface_index(inlier_mask, min_run=5):
    """Index of the interface along the sorted profile.

    Not the last inlier: a locally flat patch of earth would be an inlier too.
    It is the end of the first run of at least min_run contiguous inliers,
    starting from the slab side (index 0). Isolated outliers (shorter than
    min_run) inside the slab are tolerated, so a single noisy point does not
    cut the slab.
    Returns an int, or None if there is no such run, or if the slab reaches
    the end of the scan (interface out of view).
    """
    mask = np.asarray(inlier_mask, dtype=bool)
    n = mask.size
    i = 0
    end = None
    while i < n:
        if not mask[i]:
            # gap of outliers: too long -> the slab is over
            j = i
            while j < n and not mask[j]:
                j += 1
            if end is not None and j - i >= min_run:
                break
            i = j
            continue
        j = i
        while j < n and mask[j]:
            j += 1
        if j - i >= min_run or end is not None:
            end = j - 1
        i = j
    if end is not None and end >= n - 1:
        return None
    return end


def slab_color_mask(rgb, exg_threshold=35.0, saturation_threshold=0.5):
    """True where the pixel looks like a slab (neutral beige/gray), False for earth.

    rgb: (N, 3) uint8/float. Measured in the sim: slabs ExG <= 16, sat <= 0.42;
    grass ExG ~ 75, sat ~ 0.5. ExG = 2G - R - B (excess green); the saturation
    test also catches brown earth, which is not green but more saturated.
    """
    c = np.asarray(rgb, dtype=float).reshape(-1, 3)
    r, g, b = c[:, 0], c[:, 1], c[:, 2]
    exg = 2 * g - r - b
    mx = c.max(axis=1)
    sat = (mx - c.min(axis=1)) / np.maximum(mx, 1.0)
    return (exg < exg_threshold) & (sat < saturation_threshold)


# --------------------------------------------------------------------------
# Fit on the accumulated interface points
# --------------------------------------------------------------------------
def fit_local_curve(points_local, degree=1, reject=3.0):
    """Fit lateral = f(longitudinal) on interface points in a LOCAL frame.

    points_local: (N, 2) [longitudinal, lateral], expressed in the truck frame
                  (never fit y = f(x) in world: the shore loops around).
    degree: 1 -> line (gives y and theta), 2 -> adds curvature.
    reject: one refit after dropping points farther than reject * MAD.
    Returns polynomial coefficients (np.polyfit order) or None.
    """
    pts = np.asarray(points_local, dtype=float).reshape(-1, 2)
    degree = int(degree)
    if pts.shape[0] < degree + 2:
        return None
    x, y = pts[:, 0], pts[:, 1]
    # a polynomial needs some spread along the truck
    if np.ptp(x) < 1e-3:
        return None
    coeffs = np.polyfit(x, y, degree)
    res = np.abs(y - np.polyval(coeffs, x))
    mad = np.median(res)
    if reject and mad > 1e-9:
        keep = res < reject * 1.4826 * mad
        if keep.sum() >= degree + 2 and np.ptp(x[keep]) > 1e-3:
            coeffs = np.polyfit(x[keep], y[keep], degree)
    return coeffs


def interface_target(coeffs, longitudinal):
    """Lateral position of the interface at a given longitudinal position."""
    if coeffs is None:
        return None
    return float(np.polyval(coeffs, longitudinal))


# --------------------------------------------------------------------------
# 2.5D height map (objective 2b)
# --------------------------------------------------------------------------
class HeightGrid:
    """Sparse 2.5D grid in the world frame: max ground height seen per cell.

    The max is conservative (safe for the tool clearance). Only scanned cells
    exist, so memory follows the explored strip, not the whole lake.
    """

    def __init__(self, resolution=0.1):
        self.res = float(resolution)
        self.cells = {}

    def insert(self, points):
        """points: (N, 3) in the world frame."""
        pts = np.asarray(points, dtype=float).reshape(-1, 3)
        if pts.size == 0:
            return
        idx = np.floor(pts[:, :2] / self.res).astype(np.int64)
        keys, inv = np.unique(idx, axis=0, return_inverse=True)
        zmax = np.full(len(keys), -np.inf)
        np.maximum.at(zmax, inv.ravel(), pts[:, 2])
        cells = self.cells
        for (i, j), z in zip(keys.tolist(), zmax.tolist()):
            if z > cells.get((i, j), -np.inf):
                cells[(i, j)] = z

    def max_height(self, x, y, radius):
        """Max height of the cells within radius of (x, y), or None if unseen."""
        r = int(np.ceil(radius / self.res))
        ci, cj = int(np.floor(x / self.res)), int(np.floor(y / self.res))
        best = None
        r2 = (radius / self.res + 0.5) ** 2
        for i in range(ci - r, ci + r + 1):
            for j in range(cj - r, cj + r + 1):
                if (i - ci) ** 2 + (j - cj) ** 2 > r2:
                    continue
                z = self.cells.get((i, j))
                if z is not None and (best is None or z > best):
                    best = z
        return best

    def as_array(self):
        """(N, 3) cell centers with their height, for publishing."""
        if not self.cells:
            return np.zeros((0, 3))
        ij = np.array(list(self.cells.keys()), dtype=float)
        z = np.array(list(self.cells.values()))
        return np.column_stack([(ij + 0.5) * self.res, z])

    @classmethod
    def from_array(cls, arr, resolution):
        grid = cls(resolution)
        arr = np.asarray(arr, dtype=float).reshape(-1, 3)
        idx = np.floor(arr[:, :2] / grid.res).astype(np.int64)
        grid.cells = {(int(i), int(j)): float(z) for (i, j), z in zip(idx, arr[:, 2])}
        return grid
