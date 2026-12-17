"""Ubuntu entry point. Preview is passive. Only 'run --execute' can publish."""
import argparse
import hashlib
import json
from pathlib import Path
import threading
import time
from datetime import datetime, timezone
from contextlib import closing
import cv2
import numpy as np
from .board import INNER, PRINT_MM, board_info, checked_pitch_mm, half_extents, measured_pitch
from .camera import Camera
from .feedback import Feedback
from .guard import Motion, Scene, check_path, unique
from .model import Model, angle, route
from .solver import solve
from .vision import detect


def save(path, data):
    tmp = path.with_suffix(path.suffix+".part")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf8")
    tmp.replace(path)


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def configure():
    print("实测尺寸均填毫米。仅保存参数，不连接设备。")
    print("配套 A4 板为 10×7 格。请测量黑白图案的实际总宽和总高，不包含纸张白边。")
    width = float(input(f"棋盘实测宽度 mm（回车用 {PRINT_MM[0]:g}） > ").strip() or PRINT_MM[0])
    height = float(input(f"棋盘实测高度 mm（回车用 {PRINT_MM[1]:g}） > ").strip() or PRINT_MM[1])
    cfg = {
        "inner_cols": INNER[0],
        "inner_rows": INNER[1],
        "measured_pitch_mm": measured_pitch(width, height),
        "opening_mm": float(input("两指实际总开口 mm，采集期间保持不动 > ")),
        "base_height_mm": float(input("基座安装面高于工作台的距离 mm，齐平填 0 > ")),
        "boxes_mm": [],
        "namespace": "",
        "image": "/camera/camera/color/image_raw",
        "info": "/camera/camera/color/camera_info"
    }
    print("按 base_link 坐标系添加障碍物包围盒，含安全余量。工作台平面和棋盘图案已自动建模。")
    while True:
        raw = input("其他障碍物中心 x y z 和全长 sx sy sz（mm，空格隔开），结束按回车 > ").strip()
        if not raw:
            break
        cfg["boxes_mm"].append([float(x) for x in raw.split()])
    validate(cfg)
    return cfg


def validate(cfg):
    c, r = cfg["inner_cols"], cfg["inner_rows"]
    if not all(type(n) is int and 3 <= n <= 50 for n in (c, r)):
        raise ValueError("内角点行列数必须为 3~50 的整数")
    # Old setup files contain both the measured pair and its average.
    # Prefer the original measurements. Only scalar-only files need a fallback.
    if "measured_pitch_mm" in cfg:
        sx, sy = checked_pitch_mm(cfg["measured_pitch_mm"])
    else:
        sx = sy = float(cfg["square_mm"])
    width, height = (float(cfg[k]) for k in ("opening_mm","base_height_mm"))
    if not (1 <= sx <= 200 and 1 <= sy <= 200 and 0 <= width <= 100 and 0 <= height <= 1000):
        raise ValueError("请核对方格、夹爪开口、基座高度，均用 mm")
    for b in cfg["boxes_mm"]:
        if len(b)!=6 or not np.isfinite(b).all() or min(b[3:])<=0:
            raise ValueError("障碍物需为 6 个数，后三个全长必须为正")
    if any(not cfg[key].startswith("/") for key in ("image", "info")):
        raise ValueError("相机话题须为绝对名")
    return c, r, (sx/1000, sy/1000)


def show_board(cfg):
    info = board_info(validate(cfg))
    w, h = info["pattern_mm"]
    x, y = info["pitch_mm"]
    print(f"棋盘图案 {w:g} × {h:g} mm，横向格距 {x:.6f} mm，纵向格距 {y:.6f} mm")


def update_board(path, width, height):
    """Migrate only the board fields. Never replace a previous backup."""
    cfg = read(path)
    if (cfg["inner_cols"], cfg["inner_rows"]) != INNER:
        raise ValueError("更新仅适用于 9×6 内角点的 10×7 格打印件")
    new = dict(cfg, measured_pitch_mm=measured_pitch(width, height))
    new.pop("square_mm", None)
    show_board(new)
    if cfg == new:
        print("配置已匹配，无需更改")
        return
    backup = path.with_name(path.name + ".bak")
    if backup.exists():
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        backup = path.with_name(f"{path.name}.{stamp}.bak")
    with backup.open("xb") as f:
        f.write(path.read_bytes())
    save(path, new)
    print(f"已更新 {path}，原文件保存在 {backup}。请重新 preview。")


def obstacles(cfg, board):
    h = float(cfg["base_height_mm"])/1000
    # The base touches the supporting plane. Leave just 2 mm under the mount.
    # A separate inflated box protects the whole printed pattern and its backing.
    radius = np.abs(board[:3,:3]) @ half_extents(*validate(cfg)) + 0.045
    boxes = [[0,0,-h-0.102, 3.,3.,0.2], [*board[:3,3], *(2*radius)]]
    boxes += [(np.asarray(b)/1000).tolist() for b in cfg["boxes_mm"]]
    return boxes


def snapshot(node, fb, camera, model, pattern, folder, key, active, board=None):
    for attempt in range(3):
        before, a = fb.settled(active)
        frame = camera.get(max(before, node.get_clock().now().nanoseconds))
        after, b = fb.settled(active)
        if not before <= frame["stamp_ns"] <= after or np.max(np.abs(a-b)) > 0.0007:
            raise RuntimeError("曝光前后关节变化过大或图像时间戳与 CAN 不一致")
        q = (a+b)*0.5
        F = model.fk(q)
        expected = None if board is None else np.linalg.inv(F @ model.X) @ board
        if not cv2.imwrite(str(folder / f"{key}.png"), frame["gray"]):
            raise RuntimeError("无法写入原始灰度图")
        try:
            obs = detect(frame["gray"], frame["K"], frame["D"], *pattern, expected=expected)
            break
        except ValueError as exc:
            if attempt == 2:
                raise
            print(f"当前姿态重新采图，{exc}", flush=True)
    sample = dict(id=key, q=q.tolist(), T_base_flange=F.tolist(),
                  T_camera_board=obs["T_camera_board"].tolist(), reproj_px=obs["reproj_px"],
                  corners=obs["corners"].tolist(), stamp_ns=frame["stamp_ns"],
                  bracket_ns=[before, after], q_before=a.tolist(), q_after=b.tolist())
    return q, frame, sample


def fingerprint(model):
    return hashlib.sha256(model.urdf.read_bytes()+model.srdf.read_bytes()).hexdigest()


def camera_id(f):
    return dict(frame_id=f["frame_id"], K=f["K"].tolist(), D=f["D"].tolist(),
                shape=list(f["gray"].shape), distortion_model=f["distortion_model"])


def verify_plan(plan, model, cfg, frame, q, C):
    if plan.get("board_geometry") != board_info(validate(cfg)):
        raise ValueError("预览未记录当前双轴格距或尺寸已改变，请重新预览")
    if (plan["config"] != cfg or plan["model"] != fingerprint(model)
            or plan["camera"] != camera_id(frame)):
        raise ValueError("配置、模型或相机发生变化，请重新预览")
    if not 0 <= time.time()-plan["created"] <= 1800:
        raise ValueError("预览已过期，请重新预览")
    if np.max(np.abs(q-np.asarray(plan["seed"]))) > 0.005:
        raise ValueError("已偏离预览起点，请重新预览")
    previous = np.array(plan["C"])
    # Always reindex the new reference in the saved convention.
    delta = np.linalg.inv(previous) @ C
    if np.linalg.norm(delta[:3,3]) > 0.006 or angle(delta) > np.deg2rad(2.0):
        raise ValueError("棋盘相对相机已移动，请重新预览")
    if not 24 <= len(plan["path"]) <= 40:
        raise ValueError("预览轨迹无效")
    if not np.allclose(np.asarray(plan["boxes"]), np.asarray(obstacles(cfg, np.asarray(plan["board"]))), atol=1e-9,rtol=0):
        raise ValueError("场景参数错误")


def task(args, cfg, folder, node, model, fb, camera):
    active = args.command == "run"
    ns = cfg["namespace"].rstrip("/")
    pattern = validate(cfg)
    plan = read(args.plan) if active else None
    q, frame, first = snapshot(node, fb, camera, model, pattern, folder, "seed", active,
                               np.asarray(plan["board"]) if active else None)
    unique(node, ns)
    C = np.array(first["T_camera_board"])
    model.check(q, q)
    board = model.fk(q) @ model.X @ C
    boxes = obstacles(cfg, board)
    save(folder/"seed.json", first)
    pic = cv2.cvtColor(frame["gray"], cv2.COLOR_GRAY2BGR)
    cv2.drawChessboardCorners(pic, pattern[:2], np.float32(first["corners"]).reshape(-1,1,2), True)
    cv2.imwrite(str(folder/"preview.png"),pic)
    if active:
        verify_plan(plan, model, cfg, frame, q, C)
        # Preserve both preview and measured estimates of the board volume.
        boxes.append(plan["boxes"][1])
    with closing(Scene(model, folder, boxes, cfg["opening_mm"]/1000)) as scene:
        if not scene.clear(q):
            raise RuntimeError("起点碰撞，请核对场景 " + scene.last)
        if not active:
            path = route(model,q,C,frame,pattern,scene.clear)
            plan = dict(config=cfg, board_geometry=board_info(pattern),
                        model=fingerprint(model), camera=camera_id(frame), seed=q.tolist(),
                        C=C.tolist(), board=board.tolist(), boxes=boxes, path=path, created=time.time())
            save(folder/"plan.json", plan)
            print(f"仅预览，已找到 {len(path)} 个视角。检查 preview.png、boxes.txt 和 path.csv。")
            with (folder/"path.csv").open("w") as f:
                print("index,split,j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad,j7_rad,x_m,y_m,z_m",file=f)
                for i,p in enumerate(path):
                    print(i+1,p["split"],*p["q"],*model.fk(p["q"])[:3,3],sep=",",file=f)
            print("计划文件", folder/"plan.json")
            return 0
        # Recompute every goal from the saved passive observation. An edited joint
        # list must never become an arbitrary command interface.
        seed = np.asarray(plan["seed"])
        with closing(Scene(model, folder, plan["boxes"], cfg["opening_mm"]/1000)) as original:
            expected = route(model,seed,np.asarray(plan["C"]),frame,pattern,original.clear)
        if (len(expected)!=len(plan["path"]) or any(
            p["split"]!=e["split"] or not np.allclose(p["q"],e["q"],atol=1e-7,rtol=0)
            for p,e in zip(plan["path"],expected))):
            raise RuntimeError("复算结果与预览不一致，请重新预览")
        save(folder/"plan.json",plan)
        prev = q
        for step in expected:
            target = np.array(step["q"])
            check_path(model,scene,seed,prev,target)
            prev=target
        count = 1 if args.pilot else len(expected)
        print(f"即将运行 {count} 个视角，机械臂可能随时运动。确认场景、起点、固定夹爪、人员隔离和硬件急停。")
        if input("确认现场安全并开始运动请输入 NERO > ").strip() != "NERO":
            raise RuntimeError("已取消")
        if time.time()-plan["created"] > 1800:
            raise RuntimeError("预览过期")
        motion = Motion(node, ns, fb)
        samples = []
        last = q
        for i, step in enumerate(expected[:count],1):
            key = f"{i:03d}"
            print(f"[{i}/{count}] {step['split']}",flush=True)
            _, actual = fb.settled(True)
            if np.max(np.abs(actual-last)) > 0.002:
                raise RuntimeError("实测起点改变")
            # Require a live image stream and board before starting the next segment.
            if i == 1:
                snapshot(node,fb,camera,model,pattern,folder,"before",True,board)
            else:
                camera.get(node.get_clock().now().nanoseconds)
            goal = np.array(step["q"])
            motion.drive(model,scene,seed,actual,goal)
            last, _, obs = snapshot(node,fb,camera,model,pattern,folder,key,True,board)
            if np.max(np.abs(last-goal)) > 0.006:
                raise RuntimeError("采集时已偏离目标")
            obs["split"] = step["split"]
            samples.append(obs)
            save(folder/"samples.json",samples)
        if args.pilot:
            print("单段验收完成，停在当前位置。请重新 preview 后再跑全程。")
            return 0
    result = solve(samples)
    result.update(parent_frame="flange_link", child_frame=frame["frame_id"],
                  camera=camera_id(frame), model=fingerprint(model), board_geometry=board_info(pattern))
    save(folder/"result.json",result)
    stats = result["check"]
    print("留出集", stats["count"], "组，位置 RMS %.3f mm，最大 %.3f mm，角度 RMS %.3f°" %
          (stats["rms_mm"],stats["max_mm"],stats["rms_deg"]))
    print("固定板一致性", "通过" if result["consistency_pass"] else "未通过", result["note"])
    return 0 if result["consistency_pass"] else 2


def main():
    parser = argparse.ArgumentParser(description="Nero + D435 固定棋盘手眼标定")
    parser.add_argument("--config",type=Path,default=Path("site.json"))
    sub = parser.add_subparsers(required=True,dest="command")
    sub.add_parser("setup",help="录入实测参数")
    update = sub.add_parser("update-board", help="备份现有配置并更新实测棋盘尺寸，不连接设备")
    update.add_argument("--width-mm", type=float, default=PRINT_MM[0], help="10 格总宽，默认 %(default)g mm")
    update.add_argument("--height-mm", type=float, default=PRINT_MM[1], help="7 格总高，默认 %(default)g mm")
    sub.add_parser("preview",help="只读预览，不发布控制指令")
    run = sub.add_parser("run",help="低速实机采集，需要已核验计划")
    run.add_argument("plan",type=Path)
    run.add_argument("--execute",action="store_true",required=True)
    run.add_argument("--pilot",action="store_true",help="只试第一段，之后需要重新预览")
    args=parser.parse_args()
    if args.command == "update-board":
        update_board(args.config, args.width_mm, args.height_mm)
        return 0
    if args.command=="setup":
        cfg=configure()
        show_board(cfg)
        with args.config.open("x",encoding="utf8") as f:
            json.dump(cfg,f,indent=2)
        print("已保存",args.config)
        return 0

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from ament_index_python.packages import get_package_share_directory
    cfg = read(args.config)
    show_board(cfg)
    model = Model(get_package_share_directory("nero_d435_assets"))
    folder = Path("sessions") / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    folder.mkdir(parents=True,exist_ok=False)
    print("本次目录", folder, flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node("nero_calibration")
    executor = SingleThreadedExecutor()
    try:
        fb = Feedback(node,cfg["namespace"])
        camera = Camera(node,cfg["image"],cfg["info"])
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
        return task(args,cfg,folder,node,model,fb,camera)
    finally:
        executor.shutdown(timeout_sec=2.)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (Exception,KeyboardInterrupt) as exc:
        raise SystemExit(f"任务中止，{exc}。已停止本程序发令，未下发回零或断使能力矩指令。请确认实机状态，危险时使用硬件急停。")
