# Lightweight regression tests for PuppetEngine math (requires panda3d).
import math
import sys
import pathlib

sys.path.insert(0, str(pathlib.Path(__file__).parent))

from physics_math import (
    box_normalize_to_circle,
    sanitize_float,
    sanitize_vec3,
    is_bad_vec3,
    SpringDamper1D,
    calculate_radial_explosion_impulse,
    calculate_ricochet_reflection,
    calculate_ballistica_punch_momentum,
)
from panda3d.core import Vec3


def test_diagonal_input_is_not_faster():
    x, y = box_normalize_to_circle(1.0, 1.0)
    assert abs(math.hypot(x, y) - 1.0) < 1e-6


def test_sanitize_float_kills_nan():
    assert sanitize_float(float("nan"), 3.0) == 3.0
    assert sanitize_float(float("inf"), 1.0) == 1.0
    assert sanitize_float("nope", 2.0) == 2.0


def test_bad_vec():
    assert is_bad_vec3(Vec3(float("nan"), 0, 0))
    v = sanitize_vec3(Vec3(float("inf"), 1, 2))
    assert v.x == 0.0


def test_spring_damper_reaches_target():
    s = SpringDamper1D(0.0, omega=20.0, zeta=1.0)
    pos = 0.0
    for _ in range(120):
        pos = s.update(1.0, 1.0 / 60.0)
    assert abs(pos - 1.0) < 0.02


def test_spring_damper_survives_nan_target():
    s = SpringDamper1D(0.5, omega=16.0, zeta=1.0)
    out = s.update(float("nan"), 0.016)
    assert math.isfinite(out)


def test_explosion_impulse_is_bounded():
    impulse, ratio, inside = calculate_radial_explosion_impulse(
        Vec3(0, 0, 0), Vec3(1, 0, 0), max_force=80.0, radius=8.0
    )
    assert inside
    assert 0.0 < ratio <= 1.0
    assert impulse.length() <= 90.0 + 1e-5


def test_explosion_outside_radius():
    impulse, ratio, inside = calculate_radial_explosion_impulse(
        Vec3(0, 0, 0), Vec3(50, 0, 0), max_force=80.0, radius=8.0
    )
    assert not inside
    assert ratio == 0.0
    assert impulse.lengthSquared() == 0.0


def test_ricochet_stays_off_surface():
    n = Vec3(0, 0, 1)
    r = calculate_ricochet_reflection(Vec3(0, 0, -1), n, spread=0.0)
    assert r.dot(n) > 0.0


def test_punch_momentum_uses_dt():
    a = calculate_ballistica_punch_momentum(10.0, 8.0, 0, 0, 0, 0, dt=1.0 / 60.0)
    b = calculate_ballistica_punch_momentum(10.0, 8.0, 0, 0, 0, 0, dt=1.0 / 30.0)
    assert a[1] != b[1]


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    failed = 0
    for fn in tests:
        try:
            fn()
            print("ok ", fn.__name__)
        except Exception as exc:
            failed += 1
            print("FAIL", fn.__name__, exc)
    if failed:
        raise SystemExit(1)
    print(f"{len(tests)} tests passed")
