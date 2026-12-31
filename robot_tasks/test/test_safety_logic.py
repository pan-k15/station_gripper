from robot_tasks.safety_logic import ESTOP, OK, PAUSED, SafetyLogic


def make(now=0.0):
    s = SafetyLogic(['left', 'right'], clear_time=1.0, ramp_time=1.0, curtain_timeout=0.5)
    for c in ('left', 'right'):
        s.curtain(c, False, now)
    return s


def run(s, begin, end, dt=0.02, broken=()):
    out, n = [], round((end - begin) / dt)
    for i in range(n + 1):
        t = begin + i * dt
        for c in ('left', 'right'):
            s.curtain(c, c in broken, t)
        out.append((t, *s.step(t)))
    return out


def test_full_speed_when_clear():
    assert run(make(), 0, 3)[-1][1:] == (OK, 1.0)


def test_no_movement_before_the_curtains_report():
    s = SafetyLogic(['left', 'right'], 1.0, 1.0, 0.5)
    assert s.step(0.0) == (PAUSED, 0.0)
    s.curtain('left', False, 0.1)
    assert s.step(0.1) == (PAUSED, 0.0)


def test_broken_curtain_stops_at_once_and_comes_back_with_a_ramp():
    s = make()
    run(s, 0, 3)
    s.curtain('left', True, 3.01)
    assert s.step(3.01) == (PAUSED, 0.0)
    assert all(x[1:] == (PAUSED, 0.0) for x in run(s, 3.02, 5, broken=('left',)))
    back = run(s, 5.02, 8)
    assert all(x[2] == 0.0 for x in back if x[0] < 5.98)
    ramp = [x[2] for x in back if x[0] > 5.98]
    assert all(b >= a and b - a < 0.05 for a, b in zip(ramp, ramp[1:]))
    full = next(x[0] for x in back if x[2] == 1.0)
    assert 6.8 < full < 7.2


def test_short_clear_moment_does_not_start_the_arm():
    s = make()
    run(s, 0, 3)
    run(s, 3, 4, broken=('left',))
    run(s, 4, 4.8)
    assert run(s, 4.82, 5, broken=('right',))[-1][1:] == (PAUSED, 0.0)
    assert run(s, 5.02, 5.9)[-1][1:] == (PAUSED, 0.0)


def test_silent_curtain_counts_as_broken():
    s = make()
    run(s, 0, 3)
    assert s.step(3.4)[0] == OK
    assert s.step(3.6) == (PAUSED, 0.0)


def test_estop_needs_release_and_reset():
    s = make()
    run(s, 0, 3)
    s.set_estop(True)
    assert run(s, 3.02, 4)[-1][1:] == (ESTOP, 0.0)
    assert not s.reset()
    s.set_estop(False)
    assert run(s, 4.02, 6)[-1][1:] == (ESTOP, 0.0)
    assert s.reset()
    assert run(s, 6.02, 6.9)[-1][1:] == (PAUSED, 0.0)
    assert run(s, 6.92, 9)[-1][1:] == (OK, 1.0)


def test_without_curtains():
    s = SafetyLogic([], 1.0, 1.0, 0.5)
    assert s.step(0.0) == (OK, 1.0)
