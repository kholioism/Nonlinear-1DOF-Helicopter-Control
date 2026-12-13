import dataclasses
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from heli.config import load_config
from heli.plant import SimPlant
from heli.runtime import ARMED, FAULT, RUNNING, ControlLoop


def make(ctrl="smc", **cfg_over):
    cfg = load_config()
    cfg["sim"]["realtime"] = False
    cfg["log"]["auto"] = False
    for k, v in cfg_over.items():
        cfg[k].update(v)
    loop = ControlLoop(cfg, SimPlant(cfg))
    loop.handle({"cmd": "select", "name": ctrl})
    loop.step()                    # first packet (IMU flag, initial angle)
    while not loop.sensors.bias_ready:
        loop.step()
    loop.handle({"cmd": "arm"})
    while loop.state != ARMED:
        loop.step()
    return loop


def run_for(loop, seconds):
    t0 = loop.t
    while loop.t - t0 < seconds:
        loop.step()


def test_angle_convention_down_is_zero():
    """0 deg = arm hanging down, 90 deg = horizontal: with no thrust the sim arm rests on its
    lower stop (40 deg), and both the STM32 angle and the Pi accel estimate agree."""
    loop = make("smc")
    loop.handle({"cmd": "disarm"})
    run_for(loop, 3)
    assert abs(math.degrees(loop.plant.th) - 40) < 0.01
    assert abs(math.degrees(loop.est.theta) - 40) < 0.5            # default: angle from the STM32
    loop = make("smc", sensors={"imu_processing": "pi"})
    loop.handle({"cmd": "disarm"})
    run_for(loop, 3)
    assert abs(math.degrees(loop.est.theta) - 40 - loop.cfg["sim"]["accel_tilt_deg"]) < 1.5


def test_smc_reaches_setpoint_with_model_mismatch():
    loop = make("smc")
    loop.handle({"cmd": "ref", "deg": 80})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    assert loop.state == RUNNING
    assert abs(math.degrees(loop.est.theta) - 80) < 0.5


def test_pid_reaches_setpoint():
    loop = make("pid")
    loop.handle({"cmd": "ref", "deg": 90})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    assert abs(math.degrees(loop.est.theta) - 90) < 0.5


def test_angle_limit_faults_and_cuts_motor():
    loop = make("manual")
    loop.handle({"cmd": "set_params", "name": "manual", "params": {"u": 1.0}})
    loop.handle({"cmd": "start"})
    run_for(loop, 6)
    assert loop.state == FAULT
    assert loop.plant.esc_us == loop.cfg["esc"]["us_off"]


def test_stm32_watchdog_when_pi_stops_sending():
    loop = make("smc")
    loop.handle({"cmd": "start"})
    run_for(loop, 1)
    for _ in range(30):            # Pi hangs: plant ticks, no commands
        loop.plant.read_state(0.05)
    assert not loop.plant.armed and loop.plant.esc_us == loop.cfg["esc"]["us_off"]
    loop.step()
    assert loop.state == FAULT


# ---------------------------------------------------------------- gyro + accelerometer
PI_IMU = {"imu_processing": "pi"}   # older mode: the Pi calibrates and filters the raw IMU


def test_accel_zero_finds_mounting_tilt():
    loop = make("smc", sensors=PI_IMU)
    loop.handle({"cmd": "disarm"})
    loop.plant.th, loop.plant.w = math.pi / 2, 0.0  # arm held horizontal (90 deg)
    loop.plant.stop_min = loop.plant.stop_max = math.pi / 2
    loop.handle({"cmd": "zero_angle"})
    run_for(loop, 2.5)   # 200 samples at 100 Hz
    tilt = loop.cfg["sim"]["accel_tilt_deg"]
    assert abs(loop.cfg["sensors"]["accel"]["zero_deg"] - tilt) < 0.2


def test_smc_true_angle_with_accel_source():
    cfg_tilt = {"accel": dict(load_config()["sensors"]["accel"], zero_deg=1.5)}
    loop = make("smc", sensors=dict(cfg_tilt, **PI_IMU))
    assert loop.sensors.source == "accel"
    loop.handle({"cmd": "ref", "deg": 80})
    loop.handle({"cmd": "start"})
    run_for(loop, 20)
    assert loop.state == RUNNING
    assert abs(math.degrees(loop.plant.th) - 80) < 1.0     # true angle, not the estimate


def test_pot_source_still_works():
    pot = dict(load_config()["sensors"]["pot"], fitted=True)
    loop = make("smc", sensors={"angle_source": "pot", "pot": pot, **PI_IMU}, estimator={"cf_tau_s": 0.15})
    loop.handle({"cmd": "ref", "deg": 80})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    assert abs(math.degrees(loop.plant.th) - 80) < 1.0


def test_imu_loss_faults_when_accel_is_the_source():
    loop = make("smc")
    loop.handle({"cmd": "start"})
    run_for(loop, 1)
    orig = loop.plant.read_state

    def no_imu(timeout):
        pkt = orig(timeout)
        return dataclasses.replace(pkt, flags=pkt.flags & ~0x04)
    loop.plant.read_state = no_imu
    run_for(loop, 0.2)
    assert loop.state == FAULT


# ---------------------------------------------------------------- your own IMU calibration/filtering
def _external(mode, **sim):
    cfg_sim = dict(load_config()["sim"], realtime=False, **sim)
    loop = make("smc", sensors={"imu_processing": mode}, sim=cfg_sim)
    assert loop.sensors.bias_ready and loop.sensors.gyro_bias == 0.0   # Pi bias step skipped
    loop.handle({"cmd": "ref", "deg": 80})
    loop.handle({"cmd": "start"})
    run_for(loop, 20)
    assert loop.state == RUNNING
    return loop


def test_external_angle_from_firmware_is_used_as_is():
    loop = _external("external_angle")
    assert abs(math.degrees(loop.plant.th) - 80) < 1.0
    assert abs(math.degrees(loop.est.theta) - loop.plant.last_accel[0] * 0.01) < 1e-6
    assert 7500 < loop.plant.last_accel[0] < 8500       # 80 deg in 0.01 deg, new convention


def test_external_axes_skip_bias_zero_and_filter():
    loop = _external("external_axes")
    assert abs(math.degrees(loop.plant.th) - 80) < 1.0
    zero_before = loop.cfg["sensors"]["accel"]["zero_deg"]
    loop.handle({"cmd": "zero_angle"})
    run_for(loop, 1)
    assert loop.cfg["sensors"]["accel"]["zero_deg"] == zero_before


def test_python_hook():
    loop = _external("python", gyro_bias_lsb=0, accel_tilt_deg=0.0)
    assert abs(math.degrees(loop.plant.th) - 80) < 1.0


# ---------------------------------------------------------------- STM32 keypad
def test_keypad_sets_setpoint_and_star_stops():
    loop = make("smc")
    loop.handle({"cmd": "start"})
    loop.plant.press_key("1")                 # rig keypad: 1 -> 90 deg
    run_for(loop, 15)
    assert loop.state == RUNNING
    assert abs(math.degrees(loop.plant.th) - 90) < 1.0
    loop.plant.press_key("*")                 # latched stop on the STM32
    run_for(loop, 0.1)
    assert loop.state == FAULT and "keypad" in loop.fault_msg
    assert loop.plant.esc_us == loop.cfg["esc"]["us_off"]
    loop.handle({"cmd": "reset"})
    run_for(loop, 0.1)
    assert not loop.plant.key_stop


def test_stm32_clamps_pulse_to_pwm_max():
    from heli import protocol as P
    loop = make("manual")
    loop.plant.send_command(P.CommandPacket(999, 1900, P.CF_ARM))   # a bad command from the Pi
    assert loop.plant.esc_us == 1350                                 # firmware PWM_MAX_US


def test_measured_acceleration_fixes_stall_from_wrong_fmax():
    """Rig case 9 Dec: model Fmax 5.9 vs real ~3.8 N. Model-only e'' cancels k and the arm stalls
    near 68 deg; with the STM32's measured theta'' (acc_meas = 1) it reaches the setpoint."""
    def run(acc_meas):
        cfg_sim = dict(load_config()["sim"], realtime=False, mismatch={"Fmax": 3.78 / 5.9})
        loop = make("smc", model={"Fmax": 5.9}, esc={"us_max": 1300}, sim=cfg_sim,
                    reference={"bandwidth_rad_s": 0.7})
        loop.handle({"cmd": "set_params", "name": "smc", "params": {      # the 9 Dec gains
            "lam": 3, "k": 40, "phi": 4, "ki": 8, "u_lpf_hz": 0, "acc_meas": acc_meas}})
        loop.handle({"cmd": "ref", "deg": 90})
        loop.handle({"cmd": "start"})
        run_for(loop, 25)
        return math.degrees(loop.plant.th)
    assert run(0.0) < 75                 # reproduces the stall
    assert abs(run(1.0) - 90) < 1.5      # measured theta'' reaches 90 deg


def _hold_roughness(ctrl, params, seconds=4.0):
    """Mean |du| per tick while holding 90 deg with a noisy measured theta'' (prop vibration)."""
    import random
    loop = make(ctrl)
    loop.handle({"cmd": "set_params", "name": ctrl, "params": params})
    loop.handle({"cmd": "ref", "deg": 90})
    loop.handle({"cmd": "start"})
    rng, read = random.Random(3), loop.plant.read_state

    def noisy(timeout):                    # +-150 deg/s^2 noise on accel[2] (theta'', 0.1 deg/s^2)
        p = read(timeout)
        a = list(p.accel)
        a[2] = max(-32768, min(32767, a[2] + int(rng.gauss(0, 1500))))
        return dataclasses.replace(p, accel=tuple(a))
    loop.plant.read_state = noisy
    run_for(loop, 12)
    us, th = [], []
    t0 = loop.t
    while loop.t - t0 < seconds:
        loop.step()
        us.append(loop.u)
        th.append(math.degrees(loop.est.theta))
    assert loop.state == RUNNING and abs(sum(th) / len(th) - 90) < 1.0
    return sum(abs(b - a) for a, b in zip(us, us[1:])) / len(us)


def test_model_acceleration_and_u_lowpass_smooth_the_command():
    """Rig 13 Dec: u jitters because the measured theta'' is noisy. acc_meas = 0 (model theta'')
    and the u low-pass both cut the jitter a lot; the integral term still removes the offset."""
    base = {"lam": 5, "k": 100, "phi": 10, "ki": 15, "x3_min": 0.25, "u_lpf_hz": 0}
    noisy = _hold_roughness("smc", dict(base, acc_meas=0.5))
    model = _hold_roughness("smc", dict(base, acc_meas=0.0))
    lpf = _hold_roughness("smc", dict(base, acc_meas=0.5, u_lpf_hz=5))
    assert model < noisy / 5
    assert lpf < noisy / 2


def test_super_twisting_reaches_setpoint_and_rejects_push():
    loop = make("sta")
    loop.handle({"cmd": "ref", "deg": 100})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    assert loop.state == RUNNING
    assert abs(math.degrees(loop.est.theta) - 100) < 0.5
    loop.plant.disturbance = 0.4           # push the rod up for 0.3 s
    run_for(loop, 0.3)
    loop.plant.disturbance = 0.0
    run_for(loop, 5)
    assert abs(math.degrees(loop.est.theta) - 100) < 0.5


def test_reference_governor_stops_lift_off_overshoot():
    """Rig 13 Dec: 40 -> 110 deg from the stop with prefilter 4 rad/s overshot past 135 deg. The
    reference ran ahead while the arm sat on the stop and the motor spun up. max_lead_deg caps
    how far the prefilter target may lead the measured angle."""
    def peak(lead):
        sim = dict(load_config()["sim"], realtime=False,
                   mismatch={"J": 1.1, "b": 1.3, "Fmax": 1.3, "tau_m": 2.5})
        loop = make("smc", reference={"bandwidth_rad_s": 4.0, "max_lead_deg": lead,
                                      "liftoff_bandwidth_rad_s": 0.0}, sim=sim)
        loop.handle({"cmd": "set_params", "name": "smc", "params": {
            "lam": 5, "k": 100, "phi": 20, "ki": 15, "x3_min": 0.25, "acc_meas": 0.65}})
        loop.handle({"cmd": "ref", "deg": 120})
        loop.handle({"cmd": "start"})
        top, t0 = 0.0, loop.t
        while loop.t - t0 < 10:
            loop.step()
            top = max(top, math.degrees(loop.plant.th))
        assert loop.state == RUNNING and abs(math.degrees(loop.est.theta) - 120) < 1.0
        return top
    assert peak(0.0) > 127
    assert peak(15.0) < 123


def test_exact_sine_tracks_the_commanded_sine():
    """Prefiltering the whole sine shrinks and delays it (period 8 s, w_r 2: ~80 % amplitude,
    ~1.4 s late). exact_sine prefilters only the centre and feeds the sine's exact derivatives."""
    def rms(exact):
        loop = make("smc", reference={"exact_sine": exact, "bandwidth_rad_s": 2.0})
        loop.handle({"cmd": "set_params", "name": "smc", "params": {
            "lam": 5, "k": 100, "phi": 10, "ki": 15, "acc_meas": 0.0}})
        loop.handle({"cmd": "ref", "deg": 90})
        loop.handle({"cmd": "start"})
        run_for(loop, 12)
        loop.handle({"cmd": "ref", "deg": 90, "mode": "sine", "amp_deg": 10, "period_s": 8})
        run_for(loop, 8)
        err, t0 = [], loop.t
        while loop.t - t0 < 16:
            loop.step()
            err.append(math.degrees(loop.est.theta - loop.refgen.target()) ** 2)
        assert loop.state == RUNNING
        return math.sqrt(sum(err) / len(err))
    assert rms(False) > 4.0
    assert rms(True) < 0.7


def test_liftoff_bandwidth_caps_the_prefilter_until_the_arm_arrives():
    loop = make("smc", reference={"bandwidth_rad_s": 4.0, "liftoff_bandwidth_rad_s": 2.0})
    loop.handle({"cmd": "ref", "deg": 90})
    loop.handle({"cmd": "start"})
    assert loop.refgen.lifting
    run_for(loop, 15)
    assert not loop.refgen.lifting and abs(math.degrees(loop.est.theta) - 90) < 0.5


def test_switching_functions_tanh_and_power_rate():
    from heli.controllers.smc import _switch
    assert _switch(5.0, 10.0, "sat", 0.7) == 0.5 and _switch(50.0, 10.0, "sat", 0.7) == 1.0
    assert abs(_switch(10.0, 10.0, "tanh", 0.7) - math.tanh(1.0)) < 1e-12
    assert abs(_switch(-40.0, 10.0, "power", 0.5) + 2.0) < 1e-12      # -|4|^0.5
    assert _switch(-3.0, 0.0, "tanh", 0.7) == -1.0                     # phi = 0 -> sign
    for sw, extra in (("tanh", {"phi": 7}), ("power", {"alpha": 0.7})):
        loop = make("smc")
        loop.handle({"cmd": "set_params", "name": "smc", "params": dict(extra, switch=sw)})
        assert loop.ctrl.g["switch"] == sw
        loop.handle({"cmd": "ref", "deg": 95})
        loop.handle({"cmd": "start"})
        run_for(loop, 15)
        assert loop.state == RUNNING and abs(math.degrees(loop.est.theta) - 95) < 0.5
    loop.handle({"cmd": "set_params", "name": "smc", "params": {"switch": "bogus"}})
    assert loop.ctrl.g["switch"] == "power"                            # unknown option ignored
    assert loop.ctrl.schema()["switch"]["options"] == ["sat", "tanh", "power"]


def test_x3_min_scales_feedback_only_not_the_hover_feedforward():
    """Below x3_min, u_eq must still return the motor speed it already has (no bias from the clamp)."""
    from heli.controllers.base import ControllerInput, Reference
    from heli.controllers.smc import SMC
    cfg = load_config()
    c = SMC(cfg["model"], {"lam": 5, "k": 100, "phi": 10, "ki": 0, "x3_min": 0.5, "acc_meas": 1.0,
                           "u_lpf_hz": 0})
    th = math.radians(60)
    _, info = c.update(ControllerInput(theta=th, omega=0.0, x3=0.3, u_prev=0.3, alpha=0.0),
                       Reference(r=th), 0.01)
    assert abs(info["u_eq"] - 0.3) < 1e-9 and abs(info["s"]) < 1e-9   # old code gave 0.3^2/0.5 = 0.18
    # closed loop: x3_min above every hover throttle still holds a low and a high angle
    for deg in (50, 105):
        loop = make("smc")
        loop.handle({"cmd": "set_params", "name": "smc", "params": {"x3_min": 0.9}})
        loop.handle({"cmd": "ref", "deg": deg})
        loop.handle({"cmd": "start"})
        run_for(loop, 25)
        assert loop.state == RUNNING and abs(math.degrees(loop.est.theta) - deg) < 0.5


def test_e_max_limits_the_return_speed_after_a_big_push():
    """|e| > e_max: s and the integral see the clamped error, so a 20 deg and a 30 deg dip ask for the
    same return (s'' -> fixed approach speed lam*e_max/2) instead of a full-thrust burst."""
    from heli.controllers.base import ControllerInput, Reference
    from heli.controllers.smc import SMC
    cfg = load_config()
    g = {"lam": 10, "k": 250, "switch": "tanh", "phi": 7, "ki": 25, "x3_min": 0.25, "acc_meas": 0.0,
         "u_lpf_hz": 0, "e_max_deg": 5}
    r = math.radians(110)
    out = []
    for dip in (20, 30):
        c = SMC(cfg["model"], g)
        u, info = c.update(ControllerInput(theta=r - math.radians(dip), omega=0.0, x3=0.4, u_prev=0.4),
                           Reference(r=r), 0.01)
        out.append((info["s"], u, c.z))
    assert abs(out[0][0] - out[1][0]) < 0.2 * abs(out[0][0])        # same demand (gravity term differs)
    assert abs(out[0][2] - out[1][2]) < 1e-12                        # integral saw the clamped 5 deg
    c = SMC(cfg["model"], dict(g, e_max_deg=0))
    _, info0 = c.update(ControllerInput(theta=r - math.radians(30), omega=0.0, x3=0.4, u_prev=0.4),
                        Reference(r=r), 0.01)
    assert abs(info0["s"]) > 3 * abs(out[1][0])                      # unclamped: much harder push
    # closed loop: still holds and recovers from a push with the clamp on
    loop = make("smc")
    loop.handle({"cmd": "set_params", "name": "smc", "params": {"e_max_deg": 5}})
    loop.handle({"cmd": "ref", "deg": 110})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    loop.plant.disturbance = -0.5
    run_for(loop, 0.4)
    loop.plant.disturbance = 0.0
    run_for(loop, 8)
    assert loop.state == RUNNING and abs(math.degrees(loop.est.theta) - 110) < 0.5


def test_governor_does_not_drag_the_setpoint_during_a_push():
    """After arrival a push (or a hand holding the arm) must leave r at the setpoint."""
    loop = make("smc")
    assert loop.cfg["reference"]["max_lead_deg"] > 0
    loop.handle({"cmd": "ref", "deg": 110})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    loop.plant.disturbance = -0.6               # hold the arm down ~20 deg for 1 s
    lo, r_min, r_max = 180.0, 180.0, 0.0
    t0 = loop.t
    while loop.t - t0 < 1.0:
        loop.step()
        lo = min(lo, math.degrees(loop.est.theta))
        r_min, r_max = min(r_min, math.degrees(loop.ref.r)), max(r_max, math.degrees(loop.ref.r))
    loop.plant.disturbance = 0.0
    assert lo < 110 - 12                        # the push really moved the arm past max_lead
    assert 109.9 < r_min and r_max < 110.1      # ... but not the setpoint
    run_for(loop, 6)
    assert abs(math.degrees(loop.est.theta) - 110) < 0.5
    # a new setpoint re-arms the governor
    loop.handle({"cmd": "ref", "deg": 80})
    assert loop.refgen.governing
