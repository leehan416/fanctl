"""Offline checks for battery power-saver control."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

PATH = Path(__file__).resolve().parents[1] / "daemon" / "fanctld.py"


class Stop(Exception):
    pass


def ioreg(power_in, amp, volt=12000):
    return '"Amperage" = %d\n"Voltage" = %d\n"X" = {"SystemPowerIn"=%d}' % (
        amp % (1 << 64), volt, power_in % (1 << 64))


class BatteryTests(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("fanctld_batt_test", PATH)
        self.f = f = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(f)
        f.log = lambda m: None
        self.saved, self.modes, self.smc = [], [], []
        f.write_file_safe = lambda p, d, mode=0o644: self.saved.append(json.loads(d))
        f.RUNDIR = tempfile.gettempdir()
        f.write_status = self.modes.append
        f.smcfan = lambda *a: self.smc.append(a)
        f.state["pm"] = f.pm_init()

    def loop(self, steps):
        """Drive main() through (on_ac, command) steps; returns state seen by each control tick."""
        f, ticks, it = self.f, [], iter(steps)
        cmd = [None]

        def ac():
            try:
                on, cmd[0] = next(it)
            except StopIteration:
                raise Stop
            return on

        def read_command():
            c, cmd[0] = cmd[0], None
            return c

        def tick(temp, sys_w=None):
            f.handle_command()
            ticks.append((f.state["profile"], f.state["override"], f.macmon_proc.ms))

        class Proc:
            def __init__(self, args, **kw):
                self.ms = int(args[-1])
                self.stdout = self

            def poll(self): return None
            def kill(self): pass
            def readline(self): return '{"temp":{"cpu_temp_avg":50}}'

        f.on_ac_power, f.read_command, f.control_tick = ac, read_command, tick
        f.subprocess = type("S", (), {"Popen": Proc, "PIPE": 0, "DEVNULL": 0})
        f.time = type("T", (), {"sleep": staticmethod(lambda s: None),
                                "time": staticmethod(lambda: 1000.0)})
        f.signal = type("G", (), {"signal": staticmethod(lambda *a: None),
                                  "SIGTERM": 15, "SIGINT": 2})
        f.machine_id, f.load_model, f.preflight = lambda: "M", lambda: None, lambda: True
        with self.assertRaises(Stop):
            f.main()
        return ticks

    def test_power_parsing(self):
        p = self.f.parse_battery_power
        self.assertEqual(p(ioreg(20000, 0)), (20.0, 0.0))
        self.assertEqual(p(ioreg(40000, 2000)), (40.0, 24.0))
        self.assertEqual(p(ioreg(0, -1000)), (12.0, 0.0))     # discharging, adapter reads 0
        self.assertEqual(p(ioreg(0, 0))[0], 0.0)
        self.assertEqual(p(ioreg(5, -1000)), (12.005, 0.0))   # snapshot taken while plugging in
        self.assertEqual(p(ioreg(30000, -1000)), (42.0, 0.0)) # adapter too weak, battery assists
        self.assertEqual(p(ioreg(-5, -1000)), (12.0, 0.0))    # small negative input, printed as 2^64-5

    def test_default_still_yields_on_battery(self):
        self.assertEqual(self.loop([(False, None), (False, None)]), [])
        self.assertEqual(self.modes, ["battery", "battery"])

    def test_unplug_switches_to_eco_and_replug_restores(self):
        s = self.f.state
        s.update(batt_ctl=True, profile="cool", override="custom")
        ticks = self.loop([(True, None), (False, None), (True, None)])
        self.assertEqual(ticks, [("cool", "custom", 3000), ("eco", None, 6000),
                                 ("cool", None, 3000)])

    def test_fixed_speed_set_on_battery_ends_on_replug(self):
        self.f.state.update(batt_ctl=True, profile="cool", fan_min=2000.0, fan_max=6000.0)
        ticks = self.loop([(False, "set 2317"), (True, None)])
        self.assertEqual([t[:2] for t in ticks], [("eco", "custom"), ("cool", None)])

    def test_pause_survives_unplug(self):
        self.f.state.update(batt_ctl=True, override="pause")
        self.assertEqual(self.loop([(True, None), (False, None)])[-1][1], "pause")

    def test_profile_picked_on_battery_is_temporary(self):
        self.f.state.update(batt_ctl=True, profile="cool")
        ticks = self.loop([(False, "profile quiet"), (False, None), (True, None)])
        self.assertEqual([t[0] for t in ticks], ["quiet", "quiet", "cool"])
        self.assertTrue(self.saved)
        self.assertEqual({m["profile"] for m in self.saved}, {"cool"})

    def test_toggle_on_battery(self):
        self.f.state.update(profile="cool", manual=True)
        ticks = self.loop([(False, "battery on"), (False, "battery off"), (False, None)])
        self.assertEqual([t[0] for t in ticks], ["eco"])
        self.assertEqual(self.modes, ["battery"])
        self.assertEqual(self.f.state["profile"], "cool")
        self.assertIn(("auto",), self.smc)
        self.assertIs(self.saved[-1]["batt_ctl"], False)


if __name__ == "__main__":
    unittest.main()
