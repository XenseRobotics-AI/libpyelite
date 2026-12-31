"""Native option parity between the real adapter and the offline station."""

import ast
import json
import os
import unittest
from contextlib import suppress
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from libpyelite import EliteDriverConfig, _native
from libpyelite.assembly import Assembly
from libpyelite.control_profile import describe_config, load_recipe, native_config

ROOT = Path(__file__).resolve().parents[3]


class ControlProfileTests(unittest.TestCase):
    def test_independent_sender_acknowledgement_defaults_to_enabled(self):
        assembly = Assembly("diagonal-07")
        self.assertTrue(native_config({}, "left", assembly).sync_servo_steps)
        for enabled in (False, True):
            cfg = native_config({"native_sync_servo_steps": enabled}, "right", assembly)
            self.assertEqual(cfg.sync_servo_steps, enabled)
            self.assertEqual(describe_config(cfg)["safety"]["sync_servo_steps"], enabled)

    def test_planner_uses_the_sender_timer_period(self):
        assembly = Assembly("diagonal-07")
        for dt in (0.004, 0.005, 0.008, 0.01):
            cfg = native_config({"servoj_time": dt}, "right", assembly)
            self.assertEqual(cfg.servo_period, dt)
            self.assertEqual(cfg.planner.period, dt)

    def test_sender_priority_and_offline_probe(self):
        assembly = Assembly("diagonal-08")
        self.assertEqual(native_config({}, "left", assembly).sender_rt_priority, 40)
        for priority in (0, 1, 40, 99):
            cfg = native_config({"sender_rt_priority": priority}, "right", assembly)
            self.assertEqual(cfg.sender_rt_priority, priority)
        for priority in (-1, 100):
            with self.assertRaisesRegex(ValueError, "sender_rt_priority"):
                _native.probe_sender_scheduling(priority)

    @unittest.skipUnless(hasattr(os, "sched_getscheduler"), "Linux scheduling")
    def test_sender_scheduling_does_not_change_caller(self):
        def current():
            return os.sched_getscheduler(0), os.sched_getparam(0).sched_priority

        inherited = current()
        result = _native.probe_sender_scheduling(0)
        self.assertEqual((result.policy, result.priority, result.error), (*inherited, 0))
        result = _native.probe_sender_scheduling(40)
        if result.error:
            self.assertEqual((result.policy, result.priority), inherited)
        else:
            self.assertEqual((result.policy, result.priority), (os.SCHED_FIFO, 40))
        self.assertEqual(current(), inherited)

    def test_servo_failure_tolerance_maps_to_native_sender(self):
        assembly = Assembly("diagonal-07")
        configured = native_config({"servo_failure_tolerance_ticks": 40}, "left", assembly)
        default = native_config({}, "left", assembly)
        self.assertEqual(configured.max_consecutive_write_failures, 40)
        self.assertEqual(default.max_consecutive_write_failures, 250)
        self.assertEqual(EliteDriverConfig().max_consecutive_write_failures, 1)

    def test_real_adapter_and_simulator_use_same_native_parameters(self):
        config_path = ROOT / "src/lerobot/robots/bi_elite_cs66_rt/config_bi_elite_cs66_rt.py"
        tree = ast.parse(config_path.read_text())
        config = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "BiEliteCS66RTConfig")
        defaults = {}
        for n in config.body:
            if isinstance(n, ast.AnnAssign) and isinstance(n.target, ast.Name):
                with suppress(ValueError, TypeError):
                    defaults[n.target.id] = ast.literal_eval(n.value)
        path = ROOT / "src/lerobot/robots/elite_cs66_rt/elite_cs66_rt.py"
        fn = next(
            n
            for n in ast.parse(path.read_text()).body
            if isinstance(n, ast.FunctionDef) and n.name == "_configure_native_driver"
        )
        namespace = {}
        exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), "exec"), namespace)
        for name in ("diagonal-07", "diagonal-08"):
            settings = load_recipe(ROOT / f"recipes/teleop/bi_elite_cs66_rt/{name}-taccap.yaml")
            # Exercise real overrides, not just identical defaults.
            for overrides in (
                {},
                {
                    "servoj_time": 0.008,
                    "native_ik_max_iterations": 4,
                    "native_joint_velocity_scale": 0.3,
                    "max_lin_speed": 0.12,
                    "native_joint_motion_limits": True,
                    "native_max_joint_velocity": [0.4] * 6,
                    "native_max_joint_acceleration": [2.0] * 6,
                    "native_max_joint_jerk": [10.0] * 6,
                },
            ):
                requested = settings | overrides
                effective = defaults | requested
                assembly = Assembly(name)
                for side in ("left", "right"):
                    real = EliteDriverConfig()
                    namespace["_configure_native_driver"](
                        real, SimpleNamespace(**effective), effective.get(side + "_tool_transform"),
                        side, assembly.world_from_base(side),
                    )
                    real.model_path = assembly.control_model_path(side)
                    simulated = native_config(requested, side, assembly)
                    self.assertEqual(describe_config(real), describe_config(simulated))
                    self.assertEqual(real.planner.arm_name, side)
                    self.assertEqual(simulated.planner.arm_name, side)
                    self.assertEqual(real.ik.streaming_iteration_budget, min(real.ik.max_iterations, 8))

    def test_tcp_speed_precedence_and_servoj_tuning(self):
        assembly = Assembly("diagonal-08")
        cfg = native_config(
            {"max_lin_speed": 1.0, "max_ang_speed": 3.0, "servoj_lookahead_time": 0.05, "servoj_gain": 700},
            "left",
            assembly,
        )
        self.assertEqual(cfg.planner.max_linear_velocity, 1.0)
        self.assertEqual(cfg.planner.max_angular_velocity, 3.0)
        self.assertAlmostEqual(cfg.servoj_lookahead_time, 0.05, places=6)
        self.assertEqual(cfg.servoj_gain, 700)
        with self.assertWarnsRegex(DeprecationWarning, "native_max_tcp_linear_velocity"):
            legacy = native_config({"native_max_tcp_linear_velocity": 0.8}, "left", assembly)
        self.assertEqual(legacy.planner.max_linear_velocity, 0.8)
        with (
            self.assertWarnsRegex(DeprecationWarning, "native_max_tcp_linear_velocity"),
            self.assertRaisesRegex(ValueError, "conflicts with deprecated"),
        ):
            native_config({"max_lin_speed": 1.0, "native_max_tcp_linear_velocity": 0.5}, "left", assembly)

    def test_packaged_profile_matches_recipe(self):
        for name in ("diagonal-07", "diagonal-08"):
            assembly = Assembly(name)
            profile = json.loads((assembly.root / "simulation_profile.json").read_text())
            recipe = load_recipe(ROOT / f"recipes/teleop/bi_elite_cs66_rt/{name}-taccap.yaml")
            for side in ("left", "right"):
                packaged = describe_config(native_config(profile, side, assembly))
                calibrated = describe_config(native_config(recipe, side, assembly))
                if name == "diagonal-08":
                    # The default simulator uses the model's fingertip origin with the recipe's axes.
                    np.testing.assert_allclose(np.array(packaged.pop("tool"))[:3, :3],
                                               np.array(calibrated.pop("tool"))[:3, :3])
                self.assertEqual(packaged, calibrated)
