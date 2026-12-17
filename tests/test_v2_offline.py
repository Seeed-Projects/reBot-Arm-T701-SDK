"""Offline T701-HT SDK regression tests. No Robot constructor or USB device is used."""
import importlib
import os
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import hightorque_robot as driver
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
os.environ["PYNPUT_BACKEND"] = "dummy"
from Lib import T701HT, ArmManager
from Lib.ArmManager import CONFIG, INIT_LEFT
import t701_ht_qp_ik as qp
import t701_ht_set_zero as zero
import t701_ht_moveL_rotate_control as rotate
import t701_ht_moveL_pos_control as translate
import t701_ht_keyboard_cartesian_pos_control as pos
import t701_ht_keyboard_cartesian_vel_control as vel
import t701_ht_keyboard_cartesian_vel_collision_control as collision
import t701_ht_keyboard_cartesian_pd_nullspace_lock_control as pd
import t701_ht_vr_dual_cartesian_qp_control as vr


def offline(side):
    # Allocate Python fields only. Never initialize the native Robot.
    arm = T701HT.__new__(T701HT)
    arm._init_member_variables()
    path = CONFIG[side]
    arm.config_dir = os.path.dirname(path)
    arm._load_config_file(path)
    arm._load_joint_limits()
    arm._load_gripper_limits()
    arm.gripper_installed = arm.config['robot']['gripper_installed']
    arm._load_urdf_model()
    arm._load_motor_parameters()
    arm._load_moveit_parameters()
    arm.has_gripper = False
    arm.q = np.array(INIT_LEFT) * (1 if side == "left" else -1)
    arm.get_current_pos = lambda: arm.q.copy()
    arm.get_current_vel = lambda: np.zeros(7)
    arm.get_current_state = lambda: [SimpleNamespace(position=q, num=1, fault=0,
                                                     mode=0, torque=0.) for q in arm.q]
    arm.Joint_Vel = Mock(return_value=True)
    arm.send = Mock()
    arm.send_get_motor_state_cmd = Mock()
    arm.set_brake = Mock()
    arm.pos_vel_tqe_kp_kd = Mock(return_value=True)
    return arm


class T701HTOffline(unittest.TestCase):
    def test_imports(self):
        self.assertEqual(driver.__version__, '6.1.1')
        entries = list((ROOT / 'scripts').glob('t701_ht_*.py'))
        self.assertEqual(len(entries), 14)
        for path in entries:
            importlib.import_module(path.stem)

    def test_models(self):
        for port, side in enumerate(CONFIG, 1):
            a = offline(side)
            with tempfile.TemporaryDirectory() as d:
                params = driver.parse_robot_params(a._prepare_sdk_config(CONFIG[side], d))
                self.assertEqual(params.can_ports[0].can_port_id, port)
                self.assertEqual(params.can_ports[0].motor_num, 8)
            self.assertEqual(a.model.nq, 18)
            q = np.array([.2, -.35, .25, -1., .2, .15, 1.2]) * (1 if port == 1 else -1)
            fk = a.forward_kinematics(q)
            ik = a.inverse_kinematics(fk["position"], fk["rotation"], q + .001,
                                      multi_init=False, eps=1e-6)
            np.testing.assert_allclose(a.forward_kinematics(ik)["transform"], fk["transform"], atol=2e-6)
            numeric = np.column_stack([
                (a.forward_kinematics(q + dq)["transform"][:3, 3]
                 - a.forward_kinematics(q - dq)["transform"][:3, 3]) / 2e-6
                for dq in np.eye(7) * 1e-6])
            np.testing.assert_allclose(a.get_jacobian(q)[:3], numeric, atol=1e-7)
            np.testing.assert_allclose(a.get_Gravity(q), a.get_Dynamics(q, np.zeros(7), np.zeros(7)))
            self.assertTrue(np.all(np.linalg.eigvalsh(a.get_Mass_Matrix(q)) > 0))

    def test_zero_is_explicit(self):
        mgr = Mock()
        mgr.run.return_value = {}
        with patch("builtins.input", side_effect=["1", "4", "0"]):
            zero.menu(mgr)
        mgr.run.assert_called_once_with(zero.fetch)
        mgr.go_home.assert_called_once()
        mgr.reset_mock()
        with patch("builtins.input", side_effect=["3", "0"]):
            zero.menu(mgr)
        mgr.run.assert_called_once_with("set_reset_zero")
        mgr.go_home.assert_not_called()

    def test_partial_startup(self):
        first = Mock()
        with patch.object(importlib.import_module("Lib.ArmManager"), "T701HT", side_effect=[first, RuntimeError("offline")]):
            with self.assertRaises(RuntimeError):
                ArmManager("both")
        first.set_brake.assert_called_once()

    def test_qp(self):
        arms = {side: offline(side) for side in CONFIG}
        qp.validate_dual_urdf(arms["left"], arms["right"])
        for group in [["left"], ["right"], list(CONFIG)]:
            states = []
            for side in group:
                state = qp.build_arm_state(side, arms[side], 1 if side == "left" else -1)
                arms[side].q = state["start_joint"]
                states.append(state)
            qp.configure_qp(states)
            def step(states, duration, targets, report):
                report(0., qp.solve_dual_step(states, targets(0.), .01))
            with patch.object(qp, "qp_loop", side_effect=step):
                qp.execute_dual_raise(states)
                qp.execute_dual_circles(states)

    def test_keyboard_and_vr(self):
        for side in CONFIG:
            a = offline(side)
            mirrored = side == 'right'
            target = pos.ArmTarget(a, mirrored)
            target.apply()
            target.show()
            pd.ArmPD(a, mirrored).step()
            vel.VelocityArm(a, mirrored).step()
            guard = collision.ArmVelocityArm(a, side, mirrored)
            checker = collision.UrdfSelfCollisionChecker(a)
            self.assertTrue(checker.active_pair_indices)
            collision.step_checked({side: guard}, checker)
            state = vr.build_arm_state(side, a, a.q)
            self.assertEqual(state['qp_joint_pos'].shape, (7,))

    def test_feedback(self):
        arm = offline("left")
        states = arm.get_current_state()
        arm.get_current_state = lambda: states
        arm._last_sample = [None] * 7
        arm._last_update = np.zeros(7)
        np.testing.assert_allclose(T701HT.get_current_pos(arm), arm.q)
        arm._last_update -= 1.
        with self.assertRaisesRegex(RuntimeError, "Stale"):
            T701HT.get_current_pos(arm)
        for state in states:
            state.num += 1
        T701HT.get_current_pos(arm)
        states[2].fault = 1
        with self.assertRaisesRegex(RuntimeError, "J3"):
            T701HT.get_current_pos(arm)

    def test_dual_guard(self):
        controls = {side: collision.ArmVelocityArm(offline(side), side, side == "right")
                    for side in CONFIG}
        checker = collision.UrdfSelfCollisionChecker(controls["left"].arm, dual=True)
        self.assertTrue(any(
            {checker.geom_model.geometryObjects[pair.first].name[:2],
             checker.geom_model.geometryObjects[pair.second].name[:2]} == {"l_", "r_"}
            for i, pair in enumerate(checker.geom_model.collisionPairs)
            if i in checker.active_pair_indices))
        with patch.object(checker, "check", side_effect=[([], 0.), ([("l", "r")], 1.)]):
            for ctrl in controls.values():
                ctrl.set(0, .05)
            collision.step_checked(controls, checker)
        for ctrl in controls.values():
            np.testing.assert_array_equal(ctrl.arm.Joint_Vel.call_args.args[0], np.zeros(7))

    def test_gravity_and_state(self):
        import t701_ht_gravity_compensation as gravity
        import t701_ht_gravity_compensation_with_fk as combined
        import t701_ht_forward_kinematics_test as fk
        import t701_ht_inverse_kinematics_test as ik
        import t701_ht_read_state as reader
        for side in CONFIG:
            a = offline(side)
            states = a.get_current_state()
            def refresh():
                for state in states:
                    state.num += 1
            a.get_current_state = lambda: states
            a.send_get_motor_state_cmd = refresh
            self.assertFalse(reader.fetch(a)[2])
            gravity.check_feedback(a)
            combined.report(gravity.compensate({side: a}))
            fk.show(side, a)
            ik.verify(side, a)
            a.pos_vel_tqe_kp_kd.assert_called_once()

    def test_paths(self):
        for side in CONFIG:
            a = offline(side)
            def plan(p, r):
                trajectory, fraction = a.compute_cartesian_path([
                    a.forward_kinematics(), dict(position=p, rotation=r)])
                self.assertEqual(fraction, 1.)
                a.q = trajectory[-1]
            initial = a.forward_kinematics()
            mirror = np.diag([1, -1, 1]) if side == "right" else np.eye(3)
            for delta, _ in rotate.rotations():
                plan(initial["position"], initial["rotation"] @ mirror @ delta @ mirror)
            a = offline(side)
            for delta, _, _ in translate.MOVES:
                fk = a.forward_kinematics()
                plan(np.array(fk["position"]) + delta, fk["rotation"])
            with patch.object(translate.MoveLArm, "_execute_trajectory", return_value=True):
                self.assertTrue(translate.square(a))


if __name__ == "__main__":
    unittest.main()
