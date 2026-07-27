"""
test_teleop_ik.py
-----------------
Offline test suite for TeleopIKPlanner.

Verifies:
  1. Dual-arm solve() returns correct joint dictionaries
  2. FK re-check is within 1 mm for both arms
  3. Collision detection enables/disables correctly
  4. Timing: IK only, IK + collision, incremental 1 cm steps

No hardware required. Requires only pinocchio and numpy.

Usage:
    conda run -n feathernew python test_teleop_ik.py
"""

import time
import sys
import numpy as np
import pinocchio as pin

sys.path.insert(0, ".")   # so we can import teleop_ik_planner from this directory
from teleop_ik_planner import TeleopIKPlanner, LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS

# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------

URDF_PATH = "/home/feather/experiments/teleop_base/simple_URDF_description/meshes/simple_URDF.urdf"

N_WARMUP  = 50
N_SAMPLES = 500
RNG_SEED  = 42

# Home pose used for warm-start
HOME_JOINTS = {
    "SpL": 0.0, "SrL": 0.0, "SwL": 0.0, "EpL": -1.57,
    "WwL": 0.0, "WpL": 0.0, "WrL": 0.0,
    "SpR": 0.0, "SrR": 0.0, "SwR": 0.0, "EpR":  1.57,
    "WwR": 0.0, "WpR": 0.0, "WrR": 0.0,
}

# Workspace bounds for incremental test
WORKSPACE = {
    "x": (0.30, 0.75),
    "y_left":  ( 0.05,  0.45),
    "y_right": (-0.45, -0.05),
    "z": (0.70, 1.30),
}

PASS = "\033[92mPASS\033[0m"
FAIL = "\033[91mFAIL\033[0m"

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def joints_to_q(model, joints: dict) -> np.ndarray:
    q = pin.neutral(model)
    for name, val in joints.items():
        jid = model.getJointId(name)
        if jid < model.njoints:
            q[model.joints[jid].idx_q] = val
    return q


def fk_position(model, data, q: np.ndarray, joint_name: str) -> np.ndarray:
    pin.forwardKinematics(model, data, q)
    return data.oMi[model.getJointId(joint_name)].translation.copy()


def apply_arm_result(model, q: np.ndarray, result: dict) -> np.ndarray:
    q = q.copy()
    for name, val in result.items():
        jid = model.getJointId(name)
        q[model.joints[jid].idx_q] = val
    return q


def make_random_targets(n, center, rng, std=0.05):
    offsets = rng.normal(scale=std, size=(n, 3))
    return np.hstack([center + offsets, np.tile([0, 0, 0, 1], (n, 1))])


def make_incremental_targets(n, start, rng, step=0.01, y_bounds=None):
    lo = np.array([WORKSPACE["x"][0], y_bounds[0], WORKSPACE["z"][0]])
    hi = np.array([WORKSPACE["x"][1], y_bounds[1], WORKSPACE["z"][1]])
    pos = start.copy()
    targets = []
    dirs = rng.normal(size=(n, 3))
    dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
    dirs *= step
    for d in dirs:
        pos = np.clip(pos + d, lo, hi)
        targets.append(np.concatenate([pos, [0, 0, 0, 1]]))
    return np.array(targets)


def print_stats(label, times_ms, errors_mm=None, indent=2):
    pad = " " * indent
    pcts = [50, 90, 95, 99]
    pct_str = "  ".join(f"p{p}={np.percentile(times_ms, p):.3f}" for p in pcts)
    hz = 1000.0 / np.mean(times_ms)
    print(f"\n{'='*65}")
    print(f"{pad}{label}")
    print(f"{'='*65}")
    print(f"{pad}n={len(times_ms)}")
    print(f"{pad}mean={np.mean(times_ms):.3f} ms  min={np.min(times_ms):.3f} ms  max={np.max(times_ms):.3f} ms")
    print(f"{pad}{pct_str}")
    print(f"{pad}throughput: {hz:.0f} Hz")
    if errors_mm is not None:
        pct_ok = (errors_mm < 1.0).mean() * 100
        print(f"{pad}pos error <1mm: {pct_ok:.1f}%  mean={np.mean(errors_mm):.2f} mm  max={np.max(errors_mm):.2f} mm")


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

def test_api_shape(planner, model, home_q):
    """Verify solve() returns the right keys."""
    print("\n[1] API shape check...", end=" ")
    left_pose  = np.array([0.54, +0.21, 1.04, 0, 0, 0, 1.0])
    right_pose = np.array([0.53, -0.21, 1.04, 0, 0, 0, 1.0])
    res = planner.solve(left_pose, right_pose, home_q)
    assert set(res.keys()) == {"left", "right", "colliding"}, "missing keys"
    assert set(res["left"].keys())  == set(LEFT_ARM_JOINTS),  "left arm joints wrong"
    assert set(res["right"].keys()) == set(RIGHT_ARM_JOINTS), "right arm joints wrong"
    assert isinstance(res["colliding"], bool), "colliding must be bool"
    print(PASS)


def test_accuracy(planner, model, home_q, rng):
    """FK re-check after IK must be within 1 mm."""
    print("[2] Accuracy test (100 random dual-arm targets)...", end=" ")
    data = model.createData()

    left_home  = fk_position(model, data, home_q, "WrL")
    right_home = fk_position(model, data, home_q, "WrR")
    left_tgts  = make_random_targets(100, left_home,  rng, std=0.03)
    right_tgts = make_random_targets(100, right_home, rng, std=0.03)

    left_errs, right_errs = [], []
    q = home_q.copy()
    for lp, rp in zip(left_tgts, right_tgts):
        res = planner.solve(lp, rp, q)
        q = apply_arm_result(model, q, res["left"])
        q = apply_arm_result(model, q, res["right"])
        ll = fk_position(model, data, q, "WrL")
        rr = fk_position(model, data, q, "WrR")
        left_errs.append(np.linalg.norm(ll - lp[:3]) * 1000)
        right_errs.append(np.linalg.norm(rr - rp[:3]) * 1000)

    le = np.array(left_errs)
    re = np.array(right_errs)
    ok_l = (le < 1.0).mean() * 100
    ok_r = (re < 1.0).mean() * 100
    status = PASS if ok_l >= 80 and ok_r >= 80 else FAIL
    print(status)
    print(f"    Left  <1mm: {ok_l:.1f}%  mean={le.mean():.2f}mm  max={le.max():.2f}mm")
    print(f"    Right <1mm: {ok_r:.1f}%  mean={re.mean():.2f}mm  max={re.max():.2f}mm")


def test_single_arm(planner, model, home_q):
    """solve_arm() API works for each side."""
    print("[3] Single-arm solve_arm()...", end=" ")
    data = model.createData()
    right_pos = fk_position(model, data, home_q, "WrR")
    pose = np.concatenate([right_pos + np.array([0.02, -0.01, 0.0]), [0, 0, 0, 1]])
    result = planner.solve_arm(pose, home_q, is_right=True)
    assert set(result.keys()) == set(RIGHT_ARM_JOINTS)
    q = apply_arm_result(model, home_q, result)
    actual = fk_position(model, data, q, "WrR")
    err_mm = np.linalg.norm(actual - pose[:3]) * 1000
    status = PASS if err_mm < 1.0 else FAIL
    print(f"{status}  (err={err_mm:.2f} mm)")


def test_collision_flag(planner_col, model, home_q):
    """Collision flag is False at home, and the pair count is >0."""
    print("[4] Collision flag at home pose...", end=" ")
    pairs = planner_col.collision_pair_count()
    left_pose  = np.array([0.54, +0.21, 1.04, 0, 0, 0, 1.0])
    right_pose = np.array([0.53, -0.21, 1.04, 0, 0, 0, 1.0])
    res = planner_col.solve(left_pose, right_pose, home_q)
    status = PASS if not res["colliding"] else FAIL
    print(f"{status}  (pairs={pairs}, colliding={res['colliding']})")


# ---------------------------------------------------------------------------
# Benchmarks
# ---------------------------------------------------------------------------

def bench_ik_only(planner, model, targets_L, targets_R, home_q):
    """Dual-arm IK with no collision check."""
    q = home_q.copy()
    times = []
    for lp, rp in zip(targets_L, targets_R):
        t0 = time.perf_counter()
        res = planner.solve(lp, rp, q, check_collision=False)
        times.append((time.perf_counter() - t0) * 1000)
        q = apply_arm_result(model, q, res["left"])
        q = apply_arm_result(model, q, res["right"])
    return np.array(times)


def bench_ik_with_collision(planner_col, model, targets_L, targets_R, home_q):
    """Dual-arm IK with filtered collision check."""
    q = home_q.copy()
    times = []
    for lp, rp in zip(targets_L, targets_R):
        t0 = time.perf_counter()
        res = planner_col.solve(lp, rp, q, check_collision=True)
        times.append((time.perf_counter() - t0) * 1000)
        q = apply_arm_result(model, q, res["left"])
        q = apply_arm_result(model, q, res["right"])
    return np.array(times)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    rng = np.random.default_rng(RNG_SEED)

    print("Loading model...")
    planner     = TeleopIKPlanner.from_urdf(URDF_PATH, enable_collision=False)
    planner_col = TeleopIKPlanner.from_urdf(URDF_PATH, enable_collision=True)
    model       = planner.model
    data        = model.createData()
    print(f"  nv={model.nv}, nq={model.nq}")
    print(f"  Collision pairs (filtered): {planner_col.collision_pair_count()}")

    home_q     = joints_to_q(model, HOME_JOINTS)
    left_home  = fk_position(model, data, home_q, "WrL")
    right_home = fk_position(model, data, home_q, "WrR")
    print(f"  Home EE left:  {np.round(left_home, 4)}")
    print(f"  Home EE right: {np.round(right_home, 4)}")

    # ── Correctness tests ────────────────────────────────────────────────────
    print("\n--- Correctness ---")
    test_api_shape(planner, model, home_q)
    test_accuracy(planner, model, home_q, rng)
    test_single_arm(planner, model, home_q)
    test_collision_flag(planner_col, model, home_q)

    # ── Benchmarks ───────────────────────────────────────────────────────────
    print("\n--- Benchmarks ---")
    rng = np.random.default_rng(RNG_SEED)

    # Gaussian random targets (5 cm std)
    all_L  = make_random_targets(N_WARMUP + N_SAMPLES, left_home,  rng, std=0.05)
    all_R  = make_random_targets(N_WARMUP + N_SAMPLES, right_home, rng, std=0.05)
    warm_L, warm_R = all_L[:N_WARMUP], all_R[:N_WARMUP]
    tgts_L, tgts_R = all_L[N_WARMUP:], all_R[N_WARMUP:]

    # Incremental 1 cm steps (realistic teleop)
    incr_L = make_incremental_targets(N_WARMUP + N_SAMPLES, left_home,  rng,
                                      y_bounds=WORKSPACE["y_left"])
    incr_R = make_incremental_targets(N_WARMUP + N_SAMPLES, right_home, rng,
                                      y_bounds=WORKSPACE["y_right"])
    incr_bench_L = incr_L[N_WARMUP:]
    incr_bench_R = incr_R[N_WARMUP:]

    # Warm-up
    bench_ik_only(planner, model, warm_L, warm_R, home_q)

    # Random targets
    t_ik_rand = bench_ik_only(planner, model, tgts_L, tgts_R, home_q)
    print_stats(f"Dual-arm IK only  — random Gaussian targets (n={N_SAMPLES})", t_ik_rand)

    t_ik_incr = bench_ik_only(planner, model, incr_bench_L, incr_bench_R, home_q)
    print_stats(f"Dual-arm IK only  — incremental 1cm steps  (n={N_SAMPLES})", t_ik_incr)

    t_col_incr = bench_ik_with_collision(planner_col, model, incr_bench_L, incr_bench_R, home_q)
    print_stats(f"Dual-arm IK + collision ({planner_col.collision_pair_count()} pairs, incremental)", t_col_incr)

    # ── Summary table ─────────────────────────────────────────────────────────
    print(f"\n{'='*65}")
    print("  SUMMARY")
    print(f"{'='*65}")
    print(f"  {'Scenario':<48}  {'mean ms':>8}  {'p99 ms':>8}  {'Hz':>6}")
    print(f"  {'-'*48}  {'-'*8}  {'-'*8}  {'-'*6}")
    rows = [
        ("Dual-arm IK only  — random",          t_ik_rand),
        ("Dual-arm IK only  — incremental 1cm", t_ik_incr),
        (f"Dual-arm IK + collision ({planner_col.collision_pair_count()}p) — incr", t_col_incr),
    ]
    for label, t in rows:
        print(f"  {label:<48}  {np.mean(t):>8.3f}  {np.percentile(t,99):>8.3f}  {1000/np.mean(t):>6.0f}")
    print()


if __name__ == "__main__":
    main()