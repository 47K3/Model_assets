"""Read only the physical arm topics from agx_arm_ros (single Nero).

ROS imports are local so the validation logic can be tested offline. A different
thread must spin the supplied node. An invalid or interrupted active stream
latches a fault for this instance, even if the next diagnostic packet is OK.
"""
import json
import math
import threading
import time

import numpy as np


JOINTS = tuple(f"joint{i}" for i in range(1, 8))
_FAULTS = ("undervoltage", "motor_overtemp", "driver_overcurrent",
           "driver_overtemp", "collision_tripped", "driver_error", "stall_tripped")
_STALE_NS = 200_000_000


def _joints(msg):
    names = list(msg.name)
    if (len(set(names)) != len(names) or not set(JOINTS).issubset(names)
            or len(msg.position) != len(names)):
        raise ValueError("关节反馈缺失、重名或长度错误")
    for a in (msg.position, msg.velocity, msg.effort):
        if len(a) and (len(a) != len(names) or not np.isfinite(a).all()):
            raise ValueError("关节反馈维数或数值无效")
    # A gripper or dexterous hand may be present in the same JointState.
    return np.array([msg.position[names.index(j)] for j in JOINTS], dtype=float)


def _values(status):
    # diagnostic_msgs uses byte (bytes on Humble), not necessarily int.
    if status.level not in (0, b"\x00"):
        raise ValueError(f"{status.name} 诊断异常 {status.message}")
    fields = {v.key: v.value for v in status.values}
    if len(fields) != len(status.values):
        raise ValueError("诊断字段重复")
    return fields


def _motors(msg):
    states = {s.name: s for s in msg.status}
    if set(states) != set(JOINTS) or len(msg.status) != 7:
        raise ValueError("需要七个不同的关节驱动状态")
    enabled = []
    for joint in JOINTS:
        values = _values(states[joint])
        for field in _FAULTS:
            if values[field] != "false":
                raise ValueError(f"{joint} {field} 异常或未知")
        if values["enabled"] not in ("true", "false"):
            raise ValueError(f"{joint} 使能反馈未知")
        for key in ("bus_voltage_v", "driver_temp_deg", "motor_temp_deg",
                    "bus_current", "status_raw"):
            if not math.isfinite(float(values[key])):
                raise ValueError(f"{joint} {key} 无效")
        enabled.append(values["enabled"] == "true")
    return all(enabled)


def _arm(msg):
    if len(msg.status) != 1 or msg.status[0].name != "arm":
        raise ValueError("机械臂诊断缺失或重复")
    v = _values(msg.status[0])
    for field in ("joint_angle_limit", "communication_status_joint"):
        flags = json.loads(v[field])
        if not isinstance(flags, list) or len(flags) != 7 or any(f is not False for f in flags):
            raise ValueError(f"{field} 异常或未知")
    if int(v["err_status"]) or int(v["arm_status"]) not in (0, 11, 12, 13):
        raise ValueError("机械臂故障或未知状态")
    if int(v["motion_status"]) not in (0, 1):
        raise ValueError("到位状态未知")
    # Nero CAN control only. Exclude teaching, torque, CPV and unknown modes.
    allowed = (int(v["ctrl_mode"]) == 1 and int(v["arm_status"]) == 0
               and int(v["teach_status"]) == 0 and int(v["mode_feedback"]) in range(4))
    return allowed, int(v["motion_status"]) == 0


class _Window:
    """Check every unique packet in the stationary interval, including transients."""
    def __init__(self, stamp, now, q):
        self.start = self.last = stamp
        self.received = now
        self.low = self.high = q
        self.count = 1
        self.stable = False

    def add(self, stamp, now, q):
        low, high = np.minimum(self.low, q), np.maximum(self.high, q)
        if (stamp <= self.last or stamp - self.last > 100_000_000
                or np.max(high - low) > 0.0007):
            return _Window(stamp, now, q)
        self.low, self.high, self.last = low, high, stamp
        self.count += 1
        self.stable = (self.count >= 10 and stamp - self.start >= 500_000_000
                       and now - self.received >= 500_000_000)
        return self


class Feedback:
    def __init__(self, node, ns=""):
        from diagnostic_msgs.msg import DiagnosticArray
        from sensor_msgs.msg import JointState

        self._clock = node.get_clock()
        self._cv = threading.Condition()
        self._latest = {}
        self._fault = None
        self._active = False
        self._window = None
        prefix = ("/" + ns.strip("/") if ns.strip("/") else "") + "/feedback/"
        self._subs = [
            node.create_subscription(typ, prefix + key,
                                     lambda msg, k=key, f=fn: self._receive(k, f, msg), 10)
            for key, typ, fn in (("joint_states", JointState, _joints),
                                 ("motor_status", DiagnosticArray, _motors),
                                 ("arm_status", DiagnosticArray, _arm))
        ]

    def _receive(self, key, parse, msg):
        with self._cv:
            if self._fault:
                return
            try:
                t = msg.header.stamp
                stamp = t.sec * 1_000_000_000 + t.nanosec
                now = time.monotonic_ns()
                value = parse(msg)
                if stamp <= 0 or not 0 <= t.nanosec < 1_000_000_000:
                    raise ValueError("时间戳无效")
                if not -20_000_000 <= self._clock.now().nanoseconds - stamp <= _STALE_NS:
                    raise ValueError("时间戳过期或超前，请核对主机时钟")
                if key in self._latest:
                    old, received, prev = self._latest[key]
                    if stamp < old:
                        raise ValueError("反馈时间倒退")
                    if self._active and max(stamp - old, now - received) > _STALE_NS:
                        raise ValueError("反馈中断")
                    if stamp == old:
                        # The SDK stamps joint angles with CAN joint_7. A newer
                        # joint_12/34/56 fragment can arrive before the next
                        # joint_7. Account for motion without refreshing age.
                        if key == "joint_states":
                            self._latest[key] = stamp, received, value
                            if self._window is not None:
                                w = self._window
                                w.low = np.minimum(w.low, value)
                                w.high = np.maximum(w.high, value)
                                if np.max(w.high - w.low) > 0.0007:
                                    self._window = None
                            return
                        if not np.array_equal(prev, value):
                            raise ValueError("同一时间戳收到冲突反馈")
                        return  # Driver can republish unchanged CAN samples.
                self._latest[key] = stamp, now, value
                if key == "joint_states":
                    self._window = (_Window(stamp, now, value) if self._window is None
                                    else self._window.add(stamp, now, value))
                if self._active:
                    self._require_enabled()
                    if not self._latest["arm_status"][2][1]:
                        self._window = None
            except (ValueError, KeyError, AttributeError, TypeError, OverflowError) as exc:
                self._fault = f"{key} 反馈异常，{exc}"
            self._cv.notify_all()

    def _require_enabled(self):
        if not self._latest["motor_status"][2]:
            raise ValueError("七轴驱动未全部使能")
        if not self._latest["arm_status"][2][0]:
            raise ValueError("需要普通 CAN 控制，请确认已退出示教和其他控制模式")

    def read(self, active=False):
        """Return (measurement stamp in ns, measured joint1..7 positions in rad)."""
        with self._cv:
            if self._fault:
                raise RuntimeError(self._fault)
            now, ros = time.monotonic_ns(), self._clock.now().nanoseconds
            for key in ("joint_states", "arm_status", "motor_status"):
                if key not in self._latest:
                    raise RuntimeError(f"缺少 /feedback/{key}")
                stamp, received, _ = self._latest[key]
                if now - received > _STALE_NS or not -20_000_000 <= ros - stamp <= _STALE_NS:
                    self._fault = f"{key} 反馈过期或时钟异常"
                    raise RuntimeError(self._fault)
            if active or self._active:
                try:
                    self._require_enabled()
                except ValueError as exc:
                    self._fault = str(exc)
                    raise RuntimeError(self._fault) from exc
                self._active = True
            stamp, _, q = self._latest["joint_states"]
            return stamp, q.copy()

    def settled(self, active=False, timeout=6.0):
        """Wait for new stationary samples. Never retry a fault or stale stream."""
        deadline = time.monotonic() + timeout
        with self._cv:
            self._window = None
            while time.monotonic() < deadline:
                if self._fault or len(self._latest) == 3:
                    sample = self.read(active)
                    if self._active and not self._latest["arm_status"][2][1]:
                        self._window = None
                    if self._window is not None and self._window.stable:
                        return sample
                self._cv.wait(timeout=min(0.05, max(0.0, deadline - time.monotonic())))
            missing = {"joint_states", "arm_status", "motor_status"} - self._latest.keys()
            if missing:
                raise RuntimeError("缺少反馈 " + ", ".join(sorted(missing)))
            raise RuntimeError("机械臂未确认到位或未连续稳定 0.5 秒")
