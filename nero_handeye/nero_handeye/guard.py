"""Manage the isolated MoveIt collision scene, and guard each short step."""
import queue
import subprocess
import threading
import time
from pathlib import Path
import numpy as np

from .model import NAMES, segment


class Scene:
    def __init__(self, model, folder, boxes, width):
        from ament_index_python.packages import get_package_prefix
        binary = Path(get_package_prefix("nero_handeye_checker")) / "lib/nero_handeye_checker/scene_guard"
        boxfile = folder / "boxes.txt"
        np.savetxt(boxfile, boxes, fmt="%.10f")
        self.p = subprocess.Popen([str(binary), str(model.urdf), str(model.srdf),
                                   str(boxfile), str(width)], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True, bufsize=1)
        self.results = queue.Queue()
        self.last = ""

        def read():
            try:
                for line in self.p.stdout:
                    if line.startswith("NERO_"):
                        self.results.put(line.strip())
            finally:
                self.results.put("NERO_EOF")
        threading.Thread(target=read, daemon=True).start()
        try:
            if self.next(30) != "NERO_READY":
                raise RuntimeError("MoveIt 场景初始化失败，查看终端错误")
        except BaseException:
            self.close()
            raise

    def next(self, timeout):
        try:
            return self.results.get(timeout=timeout)
        except queue.Empty:
            raise RuntimeError("碰撞检查超时，终止任务") from None

    def clear(self, q):
        self.p.stdin.write(" ".join(format(x, ".17g") for x in q)+"\n")
        self.p.stdin.flush()
        reply = self.next(2)
        if reply.startswith("NERO_BLOCK"):
            self.last = reply
            return False
        if reply != "NERO_OK":
            raise RuntimeError("碰撞检查器失联或协议错误")
        return True

    def close(self):
        if self.p.poll() is None:
            try:
                self.p.stdin.close()
                self.p.wait(timeout=2)
            except (OSError, subprocess.TimeoutExpired):
                self.p.kill()
                self.p.wait()


def check_path(model, scene, seed, current, target):
    if np.max(np.abs(current-target)) > 0.44:
        raise RuntimeError("相邻姿态跨度过大")
    for q in segment(current, target):
        model.check(q, seed)
        if not scene.clear(q):
            raise RuntimeError("路径被拒绝 " + scene.last)


def unique(node, ns, own=0):
    for topic, _ in node.get_topic_names_and_types():
        if topic.startswith(ns + "/control/"):
            allowed = own if topic == ns + "/control/move_j" else 0
            if node.count_publishers(topic) > allowed:
                raise RuntimeError("存在其他控制发布者 " + topic)
    for suffix in ("joint_states", "arm_status", "motor_status"):
        if node.count_publishers(ns + "/feedback/" + suffix) != 1:
            raise RuntimeError("需要唯一真机反馈源 " + suffix)


class Motion:
    """No enable, no home, no direct CAN. Only instantiated in explicit run mode."""
    def __init__(self, node, ns, fb):
        from sensor_msgs.msg import JointState
        from rcl_interfaces.srv import GetParameters
        self.node, self.ns, self.fb = node, ns, fb
        self.msg_type = JointState
        unique(node, ns)
        service = ns + "/agx_arm_ctrl_single_node/get_parameters"
        client = node.create_client(GetParameters, service)
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("未找到官方单臂节点 " + service)
        req = GetParameters.Request()
        req.names = ["arm_type","speed_percent","fast_mode","auto_enable","effector_type"]
        future = client.call_async(req)
        deadline = time.monotonic()+4.
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError("读取控制器设置超时")
        values = future.result().values
        if ([v.type for v in values] != [4,2,1,1,4] or values[0].string_value != "nero"
                or not 1 <= values[1].integer_value <= 5 or values[2].bool_value
                or values[3].bool_value or values[4].string_value != "none"):
            raise RuntimeError("需要 nero，speed_percent 1~5，fast_mode=false，auto_enable=false，effector_type=none")
        self.pub = node.create_publisher(JointState, ns + "/control/move_j", 1)
        deadline = time.monotonic()+3
        while self.pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        self.exclusive()

    def exclusive(self):
        unique(self.node, self.ns, own=1)
        info = self.node.get_subscriptions_info_by_topic(self.ns+"/control/move_j")
        if (len(info)!=1 or info[0].node_name!="agx_arm_ctrl_single_node"
                or info[0].node_namespace != (self.ns or "/")
                or self.pub.get_subscription_count()!=1):
            raise RuntimeError("需要唯一的松灵 move_j 接收端")

    def drive(self, model, scene, seed, start, goal):
        self.exclusive()
        check_path(model, scene, seed, start, goal)
        _, actual = self.fb.read(True)
        if np.max(np.abs(actual-start)) > 0.002:
            raise RuntimeError("规划后起点发生变化")
        delta = goal-start
        # Quintic time scaling; send only a small next target, never the full trajectory.
        duration = max(1.0, 1.875*np.max(np.abs(delta))/0.085,
                       np.sqrt(5.8*np.max(np.abs(delta))/0.20))
        n = int(np.ceil(duration*25))
        last = start
        for i in range(1, n+1):
            tick = time.monotonic()
            u = i/n
            q = start + (u**3 * (10+u*(-15+6*u))) * delta
            if i % 5 == 1:
                self.exclusive()
            _, actual = self.fb.read(True)
            if np.max(np.abs(actual-last)) > 0.017 or np.max(np.abs(actual-q)) > 0.020:
                raise RuntimeError("实际关节与下一目标偏差过大，停止发送")
            check_path(model, scene, seed, actual, q)
            if time.monotonic()-tick > 0.10:
                raise RuntimeError("检查延迟过高，停止发送")
            _, now = self.fb.read(True)
            if np.max(np.abs(now-actual)) > 0.006:
                raise RuntimeError("发送前关节异常移动")
            msg = self.msg_type()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name = NAMES[:]
            msg.position = q.tolist()
            self.pub.publish(msg)
            last = q
            time.sleep(max(0., tick+0.04-time.monotonic()))
        _, actual = self.fb.settled(True)
        if np.max(np.abs(actual-goal)) > 0.006:
            raise RuntimeError("真机未到目标位置")
        return actual
