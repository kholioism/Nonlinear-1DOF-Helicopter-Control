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


def test_smc_reaches_setpoint_with_model_mismatch():
    loop = make("smc")
    loop.handle({"cmd": "ref", "deg": -10})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    assert loop.state == RUNNING
    assert abs(math.degrees(loop.est.theta) + 10) < 0.5


def test_pid_reaches_setpoint():
    loop = make("pid")
    loop.handle({"cmd": "ref", "deg": 0})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    assert abs(math.degrees(loop.est.theta)) < 0.5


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
def test_accel_zero_finds_mounting_tilt():
    loop = make("smc")
    loop.handle({"cmd": "disarm"})
    loop.plant.th, loop.plant.w = 0.0, 0.0          # arm held horizontal
    loop.plant.stop_min = loop.plant.stop_max = 0.0
    loop.handle({"cmd": "zero_angle"})
    run_for(loop, 1.5)
    tilt = loop.cfg["sim"]["accel_tilt_deg"]
    assert abs(loop.cfg["sensors"]["accel"]["zero_deg"] - tilt) < 0.2


def test_smc_true_angle_with_accel_source():
    cfg_tilt = {"accel": dict(load_config()["sensors"]["accel"], zero_deg=1.5)}
    loop = make("smc", sensors=cfg_tilt)
    assert loop.sensors.source == "accel"
    loop.handle({"cmd": "ref", "deg": -10})
    loop.handle({"cmd": "start"})
    run_for(loop, 20)
    assert loop.state == RUNNING
    assert abs(math.degrees(loop.plant.th) + 10) < 1.0     # true angle, not the estimate


def test_pot_source_still_works():
    pot = dict(load_config()["sensors"]["pot"], fitted=True)
    loop = make("smc", sensors={"angle_source": "pot", "pot": pot}, estimator={"cf_tau_s": 0.15})
    loop.handle({"cmd": "ref", "deg": -10})
    loop.handle({"cmd": "start"})
    run_for(loop, 15)
    assert abs(math.degrees(loop.plant.th) + 10) < 1.0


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
    loop.handle({"cmd": "ref", "deg": -10})
    loop.handle({"cmd": "start"})
    run_for(loop, 20)
    assert loop.state == RUNNING
    return loop


def test_external_angle_from_firmware_is_used_as_is():
    loop = _external("external_angle")
    assert abs(math.degrees(loop.plant.th) + 10) < 1.0
    assert abs(math.degrees(loop.est.theta) - loop.plant.last_accel[0] * 0.01) < 1e-6


def test_external_axes_skip_bias_zero_and_filter():
    loop = _external("external_axes")
    assert abs(math.degrees(loop.plant.th) + 10) < 1.0
    zero_before = loop.cfg["sensors"]["accel"]["zero_deg"]
    loop.handle({"cmd": "zero_angle"})
    run_for(loop, 1)
    assert loop.cfg["sensors"]["accel"]["zero_deg"] == zero_before


def test_python_hook():
    loop = _external("python", gyro_bias_lsb=0, accel_tilt_deg=0.0)
    assert abs(math.degrees(loop.plant.th) + 10) < 1.0
