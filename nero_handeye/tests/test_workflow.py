"""End-to-end checks with synthetic joints. Never use these angles on hardware."""
import json
from pathlib import Path
from types import SimpleNamespace as NS
import time
import unittest
from unittest.mock import patch

import numpy as np

from nero_handeye.model import Model, route, visible
from nero_handeye.board import board_info, inner_points
from nero_handeye.solver import solve
from nero_handeye.guard import Motion, check_path, unique
from nero_handeye.__main__ import (camera_id, fingerprint, obstacles, validate,
                                  verify_plan)

ASSETS = Path(__file__).resolve().parents[2] / "nero_d435_assets"


class FakeScene:
    last = "blocked"
    def clear(self, q):
        return True


class Tests(unittest.TestCase):
    def setUp(self):
        self.m = Model(ASSETS)
        self.q = np.array([0., 0.4, -0.2, 1.3, -0.2, 0.1, 0.])
        self.frame = dict(gray=np.zeros((720,1280),np.uint8), D=np.zeros(5),
                          K=np.array([[900.,0,640],[0,900,360],[0,0,1]]),
                          frame_id="camera_color_optical_frame",distortion_model="plumb_bob")
        self.cfg = dict(inner_cols=9,inner_rows=6,square_mm=22,opening_mm=35,
                        base_height_mm=0,boxes_mm=[],image="/image",info="/info")
        self.C = np.eye(4)
        self.C[2,3] = 0.38

    def test_model(self):
        ref = json.loads((ASSETS/"config/camera_extrinsics_nominal.json").read_text())
        np.testing.assert_allclose(self.m.X,ref["transforms"]["nero_camera_color_optical_frame"],atol=1e-8)
        T,J=self.m.fk(self.q,True)
        for k in range(7):
            u=self.q.copy()
            u[k]+=1e-7
            np.testing.assert_allclose((self.m.fk(u)-T)[:3,3]/1e-7,J[:3,k],atol=1e-6)

    def test_route_and_solution(self):
        self.cfg["measured_pitch_mm"] = [219/10, 153/7]
        path=route(self.m,self.q,self.C,self.frame,validate(self.cfg),FakeScene().clear)
        X=self.m.X.copy()
        X[:3,3]+=[0.005,0.001,-0.004]
        Y=self.m.fk(self.q)@X@self.C
        samples=[]
        for index, p in enumerate(path):
            F=self.m.fk(p["q"])
            samples.append(dict(id=str(index),T_base_flange=F.tolist(),
                                T_camera_board=(np.linalg.inv(F@X)@Y).tolist(),
                                reproj_px=0.1,split=p["split"]))
        result=solve(samples)
        self.assertEqual(result["evaluation_mode"], "report_only")
        self.assertIsNone(result["consistency_pass"])
        self.assertLess(result["check"]["rms_mm"], 1e-4)
        self.assertFalse(result["absolute_accuracy_verified"])
        np.testing.assert_allclose(result["T_flange_camera"],X,atol=1e-6)

    def test_printed_geometry(self):
        cfg = dict(self.cfg, measured_pitch_mm=[21.9, 153/7])
        pattern = validate(cfg)
        xyz = inner_points(*pattern)
        self.assertEqual(xyz.shape, (54, 3))
        np.testing.assert_allclose(np.ptp(xyz, axis=0), [0.1752, 0.153*5/7, 0], atol=1e-12)
        np.testing.assert_allclose(xyz.mean(axis=0), np.zeros(3), atol=1e-12)
        np.testing.assert_allclose(board_info(pattern)["pattern_mm"], [219, 153])
        box = obstacles(cfg, self.C)[1]
        np.testing.assert_allclose(box[3:], [0.219 + 0.09, 0.153 + 0.09, 0.09])
        with patch("nero_handeye.model.cv2.projectPoints", return_value=(np.full((4, 2), 310.), None)) as project:
            self.assertTrue(visible(self.C, self.frame, pattern))
            np.testing.assert_allclose(np.ptp(project.call_args.args[0], axis=0), [0.219, 0.153, 0])

    def test_refuse_changes(self):
        plan=dict(config=self.cfg, board_geometry=board_info(validate(self.cfg)),
                  model=fingerprint(self.m),camera=camera_id(self.frame),
                  seed=self.q.tolist(), C=self.C.tolist(), board=self.C.tolist(),
                  boxes=obstacles(self.cfg,self.C), created=time.time(),path=[{}]*24)
        verify_plan(plan,self.m,self.cfg,self.frame,self.q,self.C)
        for key,val in (("board_geometry",{}), ("created",0), ("model","other"), ("path",[]), ("boxes",[]),
                        ("camera",{}),("seed", (self.q+0.1).tolist())):
            with self.assertRaises(ValueError):
                verify_plan(dict(plan,**{key:val}),self.m,self.cfg,self.frame,self.q,self.C)

    def test_guards(self):
        scene=FakeScene()
        scene.clear=lambda x: abs(x[0]-0.05)>0.003
        target=self.q.copy()
        target[0]=0.1
        with self.assertRaises(RuntimeError):
            check_path(self.m,scene,self.q,self.q,target)
        with self.assertRaises(RuntimeError):
            unique(NS(get_topic_names_and_types=lambda:[("/control/joint_states",[])],
                      count_publishers=lambda _topic:1),"")
        for invalid in (dict(square_mm=0),dict(opening_mm=110),dict(boxes_mm=[[0]*6])):
            with self.assertRaises(ValueError):
                validate(dict(self.cfg,**invalid))

    def test_motion_only_mock(self):
        motion=Motion.__new__(Motion)
        sent=[]
        q=self.q
        goal=q+0.03
        motion.exclusive=lambda:None
        motion.msg_type=lambda:NS(header=NS())
        motion.node=NS(get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:0)))
        motion.pub=NS(publish=lambda msg:sent.append(np.array(msg.position)))
        motion.fb=NS(read=lambda _: (1,sent[-1] if sent else q),
                     settled=lambda _: (1,sent[-1]))
        with patch("nero_handeye.guard.time.sleep"):
            motion.drive(self.m,FakeScene(),q,q,goal)
            np.testing.assert_allclose(sent[-1],goal,atol=1e-8)
            self.assertLess(np.max(np.abs(np.diff(sent,axis=0))),0.004)
            sent.clear()
            motion.fb.read=lambda _: (1,q)
            with self.assertRaises(RuntimeError):
                motion.drive(self.m,FakeScene(),q,q,goal)
            self.assertLess(len(sent),25)
