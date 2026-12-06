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
