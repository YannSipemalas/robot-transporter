import pytest

from robot_control.pid import PID


def test_proportional_only():
    pid = PID(kp=2.0, ki=0.0, kd=0.0)
    assert pid.update(setpoint=10.0, measurement=4.0, dt=0.1) == pytest.approx(12.0)


def test_integral_accumulates():
    pid = PID(kp=0.0, ki=1.0, kd=0.0)
    pid.update(1.0, 0.0, 0.5)
    assert pid.update(1.0, 0.0, 0.5) == pytest.approx(1.0)


def test_derivative_reacts_to_change():
    pid = PID(kp=0.0, ki=0.0, kd=1.0)
    pid.update(1.0, 0.0, 0.1)            # error 1.0
    out = pid.update(1.0, 0.5, 0.1)      # error 0.5 -> de/dt = -5
    assert out == pytest.approx(-5.0)


def test_output_is_clamped():
    pid = PID(kp=100.0, ki=0.0, kd=0.0, out_min=-1.0, out_max=1.0)
    assert pid.update(10.0, 0.0, 0.1) == 1.0
    assert pid.update(-10.0, 0.0, 0.1) == -1.0


def test_invalid_dt_raises():
    pid = PID(1.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        pid.update(1.0, 0.0, 0.0)


def test_closed_loop_converges():
    """Simulasi plant orde-1 sederhana: kecepatan motor mendekati setpoint."""
    pid = PID(kp=1.5, ki=0.8, kd=0.05)
    speed, dt = 0.0, 0.05
    for _ in range(400):
        u = pid.update(1.0, speed, dt)
        speed += (u - speed) * dt
    assert speed == pytest.approx(1.0, abs=0.02)


def test_anti_windup_limits_integral():
    """Saat saturasi lama, integral tidak boleh menumpuk (windup)."""
    with_aw = PID(kp=1.0, ki=1.0, kd=0.0, out_min=-1.0, out_max=1.0)
    no_aw = PID(kp=1.0, ki=1.0, kd=0.0, out_min=-1.0, out_max=1.0,
                anti_windup=False)
    for _ in range(100):  # error besar terus-menerus -> saturasi
        with_aw.update(10.0, 0.0, 0.1)
        no_aw.update(10.0, 0.0, 0.1)
    assert with_aw.integral < 1.0
    assert no_aw.integral > 50.0

    # Setelah setpoint dibalik, versi anti-windup langsung merespons
    assert with_aw.update(-10.0, 0.0, 0.1) == -1.0
    assert no_aw.update(-10.0, 0.0, 0.1) == 1.0


def test_invalid_limits_raise():
    with pytest.raises(ValueError):
        PID(1.0, 0.0, 0.0, out_min=1.0, out_max=-1.0)


def test_negative_gain_raises():
    with pytest.raises(ValueError):
        PID(-1.0, 0.0, 0.0)


def test_no_derivative_kick_on_setpoint_change():
    pid = PID(kp=0.0, ki=0.0, kd=1.0)
    pid.update(0.0, 0.0, 0.1)
    # setpoint melompat, measurement tetap -> derivatif tetap nol
    assert pid.update(10.0, 0.0, 0.1) == pytest.approx(0.0)
