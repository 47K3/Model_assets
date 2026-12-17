"""ROS-free packets with the agx_arm_ros single-arm diagnostic fields."""
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch

import numpy as np

from nero_handeye.feedback import Feedback, JOINTS, _FAULTS, _Window


def status(name, **fields):
    return Obj(name=name, level=b"\x00", message="ok",
               values=[Obj(key=k, value=str(v)) for k, v in fields.items()])


class TestFeedback(unittest.TestCase):
    def setUp(self):
        self.ns = 1_700_000_000_000_000_000
        self.callbacks = {}
        node = Obj(get_clock=lambda: Obj(now=lambda: Obj(nanoseconds=self.ns)),
                   create_subscription=lambda _, topic, cb, depth:
                       self.callbacks.update({topic: cb}))
        with patch.dict(sys.modules, {
            "diagnostic_msgs.msg": Obj(DiagnosticArray=object),
            "sensor_msgs.msg": Obj(JointState=object),
        }):
            self.fb = Feedback(node, "/nero/")

    def send(self, key, **kwargs):
        sec, ns = divmod(self.ns, 1_000_000_000)
        self.callbacks["/nero/feedback/" + key](
            Obj(header=Obj(stamp=Obj(sec=sec, nanosec=ns)), **kwargs))

    def joints(self, q=None):
        self.send("joint_states", name=["gripper", *reversed(JOINTS)],
                  position=[0.02, *reversed(q if q is not None else range(7))],
                  velocity=[], effort=[])

    def arm(self, **overrides):
        fields = dict(ctrl_mode=1, arm_status=0, mode_feedback=1, teach_status=0,
                      motion_status=0, err_status=0, joint_angle_limit="[false,false,"
                      "false,false,false,false,false]", communication_status_joint=
                      "[false,false,false,false,false,false,false]")
        fields.update(overrides)
        self.send("arm_status", status=[status("arm", **fields)])

    def motors(self, enabled=True, fault=False):
        fields = {k: "false" for k in _FAULTS}
        fields.update(enabled=str(enabled).lower(), bus_voltage_v=24, driver_temp_deg=34,
                      motor_temp_deg=33, bus_current=0.2, status_raw=64 if enabled else 0)
        statuses = [status(j, **fields) for j in JOINTS]
        if fault:
            statuses[-1].level = b"\x02"
        self.send("motor_status", status=statuses)

    def test_reordering_and_copy(self):
        with self.assertRaises(RuntimeError):
            self.fb.read()
        self.joints()
        self.arm()
        self.motors()
        stamp, q = self.fb.read(active=True)
        self.assertEqual(stamp, self.ns)
        q[:] = -1
        self.joints()  # Exact timestamp replay should not add a measurement.
        np.testing.assert_array_equal(self.fb.read()[1], np.arange(7))

    def test_disabled_preview_only(self):
        self.joints()
        self.arm(ctrl_mode=0)
        self.motors(enabled=False)
        self.fb.read()
        with self.assertRaisesRegex(RuntimeError, "使能"):
            self.fb.read(active=True)

    def test_not_arrived_during_motion_is_allowed_but_teaching_latches(self):
        self.joints()
        self.arm(motion_status=1)
        self.motors()
        self.fb.read(active=True)
        self.ns += 10_000_000
        self.arm(ctrl_mode=2, teach_status=1)
        self.ns += 10_000_000
        self.arm()
        with self.assertRaisesRegex(RuntimeError, "CAN"):
            self.fb.read(active=True)

    def test_transient_driver_fault_latches(self):
        self.joints()
        self.arm()
        self.motors()
        self.fb.read(active=True)
        self.ns += 20_000_000
        self.motors(fault=True)
        self.ns += 20_000_000
        self.motors()
        with self.assertRaisesRegex(RuntimeError, "joint7"):
            self.fb.settled(active=True)

    def test_arm_limit_flag(self):
        self.arm(joint_angle_limit="[false,false,false,false,false,false,true]")
        with self.assertRaisesRegex(RuntimeError, "angle_limit"):
            self.fb.read()

    def test_nonfinite(self):
        self.joints([0.] * 6 + [np.nan])
        with self.assertRaisesRegex(RuntimeError, "数值"):
            self.fb.read()

    def test_replayed_stamp_expires(self):
        self.joints()
        self.arm()
        self.motors()
        self.fb.read(active=True)
        # joint_12 can change before the next joint_7 timestamp.
        self.joints([0.1, 1, 2, 3, 4, 5, 6])
        self.assertAlmostEqual(self.fb.read(active=True)[1][0], 0.1)
        self.assertIsNone(self.fb._window)
        self.ns += 201_000_000
        with self.assertRaisesRegex(RuntimeError, "过期"):
            self.fb.read(active=True)

    def test_settle_window(self):
        q = np.zeros(7)
        w = _Window(0, 0, q)
        for i in range(1, 11):
            w = w.add(i * 50_000_000, i * 50_000_000, q)
            self.assertEqual(w.stable, i == 10)
        w = w.add(550_000_000, 550_000_000, q + 0.00071)
        self.assertFalse(w.stable)
        self.assertEqual(w.count, 1)

    def test_settled_requires_fresh_arrived_window(self):
        def advance(timeout):
            self.ns += 50_000_000
            self.joints()
            self.arm(motion_status=int(self.ns < start + 300_000_000))
            self.motors()

        start = self.ns
        with patch("nero_handeye.feedback.time.monotonic_ns", side_effect=lambda: self.ns), \
                patch.object(self.fb._cv, "wait", side_effect=advance):
            stamp, _ = self.fb.settled(active=True)
        self.assertGreaterEqual(stamp - start, 800_000_000)


if __name__ == "__main__":
    unittest.main()
