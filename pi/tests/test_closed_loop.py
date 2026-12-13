import dataclasses
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from heli.config import load_config
from heli.plant import SimPlant
from heli.runtime import ARMED, ARMING, DISARMED, FAULT, RUNNING, ControlLoop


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
    assert loop.plant.esc_us == 1250                                 # firmware PWM_MAX_US


def test_measured_acceleration_fixes_stall_from_wrong_fmax():
    """Rig case 9 Dec: model Fmax 5.9 vs real ~3.8 N. Model-only e'' cancels k and the arm stalls
    near 68 deg; with the STM32's measured theta'' (acc_meas = 1) it reaches the setpoint."""
    def run(acc_meas):
        cfg_sim = dict(load_config()["sim"], realtime=False, mismatch={"Fmax": 3.78 / 5.9})
        loop = make("smc", model={"Fmax": 5.9}, esc={"us_max": 1300}, sim=cfg_sim,
                    reference={"bandwidth_rad_s": 0.7})
        loop.handle({"cmd": "set_params", "name": "smc", "params": {"k": 40, "acc_meas": acc_meas}})
        loop.handle({"cmd": "ref", "deg": 90})
        loop.handle({"cmd": "start"})
        run_for(loop, 25)
        return math.degrees(loop.plant.th)
    assert run(0.0) < 75                 # reproduces the stall
    assert abs(run(1.0) - 90) < 1.5      # measured theta'' reaches 90 deg


# ---------------------------------------------------------------- arming diagnostics
class DeafPlant(SimPlant):
    """STM32 sends state but never receives the Pi's commands (Pi TX -> PA10 wire broken)."""

    def send_command(self, cmd):
        pass


def _deaf_loop():
    cfg = load_config()
    cfg["sim"]["realtime"] = False
    cfg["log"]["auto"] = False
    return ControlLoop(cfg, DeafPlant(cfg))


def test_arm_refused_when_stm32_does_not_hear_the_pi():
    loop = _deaf_loop()
    run_for(loop, 1.0)
    loop.handle({"cmd": "arm"})
    assert loop.state == DISARMED
    assert "not receiving" in loop.messages[-1]


def test_arming_times_out_with_a_reason():
    loop = _deaf_loop()
    loop.step()                     # too early to judge the link: arming is allowed
    loop.handle({"cmd": "arm"})
    assert loop.state == ARMING
    run_for(loop, 5.0)
    assert loop.state == FAULT and "arm failed" in loop.fault_msg and "pin 8" in loop.fault_msg


def test_normal_link_is_heard():
    loop = make("smc")
    assert loop.stm32_hears_us()
