"""Exercise production jump guards without drivers, sockets or robot motion."""

import re
import unittest
from types import SimpleNamespace

import numpy as np
from libpyelite import EliteDriver, EliteDriverConfig, PinkIKOptions, PlannerConfig, _native, model_path
from libpyelite.control_profile import configure_native_driver
from libpyelite.sim import LEFT


def planner(config=None):
    if config is None:
        config = PlannerConfig()
        config.max_target_translation_jump = 0.1
        config.max_target_rotation_jump = 0.3
    p = _native.Planner(model_path(), np.eye(4).ravel(), PinkIKOptions(), config)
    p.seed(LEFT)
    return p


def target_from(p, translation=0.0, rotation=0.0):
    pose = np.array(p.pose()).reshape(4, 4)
    pose[0, 3] += translation
    turn = np.array(_native.pose_from_rotvec([0, 0, 0, 0, 0, rotation])).reshape(4, 4)
    pose[:3, :3] = turn[:3, :3] @ pose[:3, :3]
    return pose


class JumpDiagnosticTests(unittest.TestCase):
    def reject(self, p, target, sequence=1):
        old_sequence = p.status().sequence
        old_q, old_pose = p.q(), p.pose()
        with self.assertRaisesRegex(ValueError, "Cartesian target jump rejected") as caught:
            p.submit(target.ravel(), sequence * 0.004, sequence)
        self.assertEqual(p.status().sequence, old_sequence)
        np.testing.assert_array_equal(p.q(), old_q)
        np.testing.assert_array_equal(p.pose(), old_pose)
        message = str(caught.exception)
        self.assertIn(f"sequence={sequence} last_accepted_sequence={old_sequence}", message)
        return message

    def check_reference(self, message, name, translation, rotation, exceeded):
        match = re.search(
            rf"; {name}=\{{translation=(\S+) m, rotation=(\S+) rad, exceeded=\[([^\]]*)\]\}}",
            message,
        )
        self.assertIsNotNone(match, message)
        self.assertAlmostEqual(float(match[1]), translation)
        self.assertAlmostEqual(float(match[2]), rotation)
        self.assertEqual(match[3], ", ".join("native_max_target_" + item + "_jump" for item in exceeded))

    def test_translation_rotation_and_combined_rejections(self):
        for distance, angle, exceeded in (
            (0.2, 0.0, ["translation"]),
            (0.0, 0.5, ["rotation"]),
            (0.2, 0.5, ["translation", "rotation"]),
        ):
            with self.subTest(exceeded=exceeded):
                p = planner()
                message = self.reject(p, target_from(p, distance, angle))
                self.assertIn("arm=unspecified", message)
                self.assertIn("previous_reference=planned_pose", message)
                for key, unit, expected in (("translation", "m", 0.1), ("rotation", "rad", 0.3)):
                    value = re.search(rf"native_max_target_{key}_jump=(\S+) {unit}", message)
                    self.assertIsNotNone(value)
                    self.assertEqual(float(value[1]), expected)
                for name in ("previous", "planned_pose"):
                    self.check_reference(message, name, distance, angle, exceeded)

    def test_two_references_can_trigger_different_limits(self):
        p = planner()
        p.submit(target_from(p, 0.04, 0.2).ravel(), 0.004, 1)
        message = self.reject(p, target_from(p, 0.12, -0.2), sequence=2)
        self.assertIn("previous_reference=previous_target", message)
        self.check_reference(message, "previous", 0.08, 0.4, ["rotation"])
        self.check_reference(message, "planned_pose", 0.12, 0.2, ["translation"])
        # Rejection did not consume sequence 2 or replace the old target.
        p.submit(target_from(p).ravel(), 0.008, 2)
        self.assertEqual(p.status().sequence, 2)

    def test_disabled_dimension_is_not_reported_as_exceeded(self):
        for disabled, enabled in (("translation", "rotation"), ("rotation", "translation")):
            with self.subTest(disabled=disabled):
                c = PlannerConfig()
                setattr(c, "max_target_" + enabled + "_jump", 0.1)
                p = planner(c)
                message = self.reject(p, target_from(p, 0.2, 0.5))
                self.assertRegex(message, rf"native_max_target_{disabled}_jump=0 (m|rad) \(disabled\)")
                self.check_reference(message, "planned_pose", 0.2, 0.5, [enabled])

    def test_disabled_guards_and_timed_reset_still_accept_large_targets(self):
        disabled = planner(PlannerConfig())
        disabled.submit(target_from(disabled, 1.0, 1.0).ravel(), 0.004, 1)
        timed = planner()
        timed.submit(target_from(timed, 1.0, 1.0).ravel(), 0.004, 1, 3.0)
        self.assertEqual(disabled.status().sequence, 1)
        self.assertEqual(timed.status().sequence, 1)

    def test_reanchor_and_small_stream_steps_remain_accepted(self):
        p = planner()
        for step in range(1, 11):
            # Far from planned output, but close to the previous accepted target.
            p.submit(target_from(p, step * 0.04, step * 0.1).ravel(), step * 0.004, step)
        # Far from previous target, but back on planned output: still accepted.
        p.submit(target_from(p).ravel(), 0.044, 11)
        self.assertEqual(p.status().sequence, 11)

    def test_retarget_after_rollback_checks_stream_but_restarts_from_feedback(self):
        p = planner()
        p.submit(target_from(p, 0.03, 0.24).ravel(), 0.0, 2645)
        p.submit(target_from(p, 0.05465, 0.4765).ravel(), 0.033, 2646)
        # 5.93 mm / 1.48 deg input step, 60.58 mm / 28.78 deg from feedback.
        target = target_from(p, 0.06058, 0.502366)
        p.tick(0.033)
        self.assertFalse(np.array_equal(p.q(), LEFT))
        p.submit_after_rollback(LEFT, target.ravel(), 0.067, 2647)
        self.assertEqual(p.status().sequence, 2647)
        np.testing.assert_array_equal(p.q(), LEFT)
        np.testing.assert_allclose(p.goal, target.ravel())
        first = np.reshape(p.tick(0.067), 6)
        self.assertLess(np.max(np.abs(first - LEFT)), 0.02)

    def test_real_jump_still_rejected_after_rollback(self):
        for distance, turn in ((0.15, 0.0), (0, 0.55)):
            p = planner()
            p.submit(target_from(p, 0.02, 0.2).ravel(), 1.0, 1)
            with self.assertRaisesRegex(ValueError, "previous_reference=previous_target") as caught:
                p.submit_after_rollback(LEFT, target_from(p, distance, turn).ravel(), 1.033, 2)
            self.assertIn("rollback_reference=true", str(caught.exception))
            self.assertEqual(p.status().sequence, 1)
            np.testing.assert_array_equal(p.tick(1.04), LEFT)

    def test_rollback_keeps_translation_continuity_and_accepts_grip_reanchor(self):
        p = planner()
        here = target_from(p)
        p.submit(target_from(p, 0.095, 0.25).ravel(), 1.0, 1)
        p.submit_after_rollback(LEFT, target_from(p, 0.12, 0.4).ravel(), 1.033, 2)
        # Far from the last input but back on the measured pose.
        p.submit_after_rollback(LEFT, here.ravel(), 1.067, 3)
        np.testing.assert_array_equal(p.tick(1.068), LEFT)

    def test_rollback_after_joint_motion_requires_proximity_to_feedback(self):
        p = planner()
        p.submit_joints(LEFT, 1.0, 1)
        with self.assertRaisesRegex(ValueError, "previous_reference=planned_pose"):
            p.submit_after_rollback(LEFT, target_from(p, rotation=0.4).ravel(), 1.033, 2)

    def test_rollback_cannot_resume_interrupted_or_expired_input(self):
        for end in ("cancel", "stale", "backwards", "seed", "intercept", "reset"):
            with self.subTest(end=end):
                p = planner()
                p.submit(target_from(p, rotation=0.28).ravel(), 1.0, 1, 3.0 if end == "reset" else 0.0)
                if end == "cancel":
                    p.cancel()
                elif end == "seed":
                    p.seed(LEFT)
                elif end == "intercept":
                    p.intercept(LEFT)
                arrival = {"stale": 1.6, "backwards": 0.99}.get(end, 1.033)
                with self.assertRaisesRegex(ValueError, "previous_reference=planned_pose") as caught:
                    p.submit_after_rollback(LEFT, target_from(p, rotation=0.31).ravel(), arrival, 2)
                self.assertIn("rollback_reference=false", str(caught.exception))
                self.check_reference(str(caught.exception), "last_accepted_target", 0, 0.03, [])

    def test_paired_hold_accepts_a_continuous_stream_without_replaying_blocked_motion(self):
        p = planner()
        p.submit(target_from(p, 0.095).ravel(), 1.0, 271)
        p.intercept(LEFT)
        np.testing.assert_array_equal(p.tick(1.01), LEFT)
        self.assertTrue(p.status().idle)
        p.intercept(LEFT)  # another held servo tick before the next input
        p.submit(target_from(p, 0.10225).ravel(), 1.033, 272)
        self.assertAlmostEqual(p.intercepted_translation_gap, 0.10225)
        p.intercept(LEFT)
        with self.assertRaisesRegex(ValueError, "Cartesian target jump rejected"):
            p.submit(target_from(p, 0.25).ravel(), 1.06, 273)
        with self.assertRaisesRegex(ValueError, "native_max_target_rotation_jump"):
            p.submit(target_from(p, 0.105, 0.4).ravel(), 1.06, 273)
        # A grip re-anchor onto the arm immediately clears the accumulated gap.
        p.submit(target_from(p).ravel(), 1.07, 273)
        self.assertEqual(p.intercepted_translation_gap, 0)
        np.testing.assert_array_equal(p.tick(1.071), LEFT)
        retreat = target_from(p, -0.02)
        p.submit(retreat.ravel(), 1.10, 274)
        for tick in range(60):
            p.tick(1.10 + tick * 0.004)
        np.testing.assert_allclose(np.reshape(p.pose(), (4, 4))[:3, 3], retreat[:3, 3], atol=0.002)

    def test_clamp_uses_shortest_arc_and_common_fraction(self):
        for distance, angle, fraction in (
            (0.02, 0.2, 1.0), (0.2, 0.2, 0.5), (0.1, 0.6, 0.5), (0.2, 0.9, 1 / 3),
            (0.0, 2 * np.pi - 0.6, 0.5),
        ):
            with self.subTest(distance=distance, angle=angle):
                p = planner()
                requested = target_from(p, distance, angle).ravel()
                p.submit_clamped(requested, 1.0, 1)
                self.assertEqual(p.status().target_clamped, fraction < 1)
                np.testing.assert_allclose(p.goal, _native.interpolate_pose(p.pose(), requested, fraction), atol=1e-9)

    def test_repeated_bad_sample_does_not_walk_the_target_or_replay_after_recovery(self):
        p = planner()
        here = np.array(p.pose())
        bad = target_from(p, 0.14, 0.42).ravel()
        p.submit_clamped(bad, 0, 1)
        limit = np.array(p.goal)
        for frame in range(1, 30):
            for tick in range(8):
                p.tick((8 * (frame - 1) + tick) * 0.004)
            if frame == 6:
                p.submit_after_rollback(p.q(), bad, 0.032 * frame, frame + 1, True)
            else:
                p.submit_clamped(bad, 0.032 * frame, frame + 1)
            self.assertTrue(p.status().target_clamped)
            np.testing.assert_allclose(p.goal, limit, atol=1e-9)
        self.assertGreater(np.linalg.norm(np.array(p.pose()) - here), 0.01)
        p.submit_clamped(here, 0.96, 31)
        self.assertFalse(p.status().target_clamped)
        np.testing.assert_allclose(p.goal, here)

    def test_clamp_does_not_change_continuous_stream_or_suppress_invalid_pose(self):
        p = planner()
        for k in range(1, 6):
            target = target_from(p, k * 0.05, k * 0.12).ravel()
            p.submit_clamped(target, k * 0.033, k)
            self.assertFalse(p.status().target_clamped)
            np.testing.assert_array_equal(p.goal, target)
        target[0] = np.nan
        with self.assertRaisesRegex(ValueError, "Invalid Cartesian"):
            p.submit_clamped(target, 0.2, 6)
        self.assertEqual(p.status().sequence, 5)
        with self.assertRaisesRegex(ValueError, "Joint target jump rejected"):
            config = PlannerConfig()
            config.max_target_joint_jump = 0.1
            planner(config).submit_joints(LEFT + 0.15, 1.0, 1)

    def test_intercepted_reference_expires_and_never_survives_cancel_or_reseed(self):
        for end in ("stale", "cancel", "seed"):
            with self.subTest(end=end):
                p = planner()
                p.submit(target_from(p, 0.095).ravel(), 1.0, 1)
                p.intercept(LEFT)
                if end == "cancel":
                    p.cancel()
                elif end == "seed":
                    p.seed(LEFT)
                arrival = 2.0 if end == "stale" else 1.033
                with self.assertRaisesRegex(ValueError, "previous_reference=planned_pose"):
                    p.submit(target_from(p, 0.10225).ravel(), arrival, 2)

    def test_translation_boundary_is_strict_and_reports_small_excess(self):
        c = PlannerConfig()
        p = planner(c)
        here = np.array(p.pose()).reshape(4, 4)
        target = target_from(p, 0.125)
        c.max_target_translation_jump = target[0, 3] - here[0, 3]
        p = planner(c)
        p.submit(target.ravel(), 0.004, 1)  # exactly at the limit
        p.seed(LEFT)  # discard previous target, retaining the accepted sequence
        # Use the delta's ULP: one ULP of the coordinate can disappear when
        # subtracting the reference coordinate to compute the displacement.
        target[0, 3] += 2 * np.spacing(c.max_target_translation_jump)
        message = self.reject(p, target, sequence=2)
        delta = float(re.search(r"previous=\{translation=(\S+) m", message)[1])
        self.assertGreater(delta, c.max_target_translation_jump)

    def test_joint_rejection_reports_all_offending_axes_and_reference(self):
        c = PlannerConfig()
        c.arm_name = "right"
        c.max_target_joint_jump = 0.1
        for has_previous in (False, True):
            with self.subTest(has_previous=has_previous):
                p = planner(c)
                reference = LEFT.copy()
                if has_previous:
                    reference += 0.05
                    p.submit_joints(reference, 0.004, 1)
                requested = reference.copy()
                requested[[1, 4]] += [0.2, -0.25]
                sequence = 2 if has_previous else 1
                with self.assertRaisesRegex(ValueError, "Joint target jump rejected") as caught:
                    p.submit_joints(requested, 0.008, sequence)
                message = str(caught.exception)
                self.assertIn(f"arm=right sequence={sequence} last_accepted_sequence={sequence - 1}", message)
                self.assertIn("reference=" + ("previous_joint_target" if has_previous else "planned_q"), message)
                limit = re.search(r"native_max_target_joint_jump=(\S+) rad", message)
                self.assertEqual(float(limit[1]), 0.1)
                axes = re.findall(r"J(\d)\{delta=(\S+) rad, target=(\S+) rad, reference=(\S+) rad\}", message)
                self.assertEqual([row[0] for row in axes], ["2", "5"])
                for row, expected in zip(axes, (0.2, 0.25), strict=True):
                    index = int(row[0]) - 1
                    self.assertAlmostEqual(float(row[1]), expected)
                    self.assertEqual(float(row[2]), requested[index])
                    self.assertEqual(float(row[3]), reference[index])
                self.assertEqual(p.status().sequence, sequence - 1)
                np.testing.assert_array_equal(p.q(), LEFT)

    def test_arm_identity_survives_profile_and_python_error_bridge(self):
        for side in ("left", "right"):
            with self.subTest(side=side):
                cfg = EliteDriverConfig()
                configure_native_driver(cfg, {"native_max_target_translation_jump": 0.1}, side=side)
                p = planner(cfg.planner)
                message = self.reject(p, target_from(p, 0.2))
                self.assertIn(f"arm={side} ", message)
                driver = EliteDriver.__new__(EliteDriver)
                driver._native = SimpleNamespace(status=lambda: SimpleNamespace(error=message))
                with self.assertRaises(RuntimeError) as caught:
                    driver.check_error()
                self.assertEqual(str(caught.exception), "Elite native servo failed: " + message)


if __name__ == "__main__":
    unittest.main()
