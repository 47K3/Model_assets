"""在已 source 的 Ubuntu 工作区执行，无需机械臂或 ROS 图。"""
from pathlib import Path
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    package = "nero_handeye_checker"
    guard = Path(get_package_prefix(package)) / "lib" / package / "scene_guard"
    assets = Path(get_package_share_directory("nero_d435_assets"))
    urdf = assets / "urdf/nero_d435.ros.urdf"
    srdf = assets / "config/nero_d435.srdf"
    zero = "0 0 0 0 0 0 0\n"
    table = "0 0 -0.502 2 2 0.04\n"
    # 根据零位 URDF 变换链得到的 D435 碰撞盒中心。只用于离线几何测试。
    camera = "0.07643509 -0.01142898 0.78290331 0.004 0.004 0.004\n"

    with tempfile.TemporaryDirectory() as directory:
        boxes = Path(directory) / "boxes.txt"

        def run(scene, queries, expected, *, startup_error=False):
            boxes.write_text(scene, encoding="ascii")
            process = subprocess.run(
                [guard, urdf, srdf, boxes, "0.04"], input=queries,
                text=True, capture_output=True, timeout=45, check=False,
            )
            lines = process.stdout.splitlines()
            if startup_error:
                passed = process.returncode == 2 and not lines
            else:
                passed = process.returncode == 0 and lines == ["NERO_READY", *expected]
            if not passed:
                raise RuntimeError(
                    f"场景检查器测试未通过，退出码 {process.returncode}，输出 {lines!r}\n"
                    f"{process.stderr[-2200:]}"
                )

        run(table, zero + "0 0 0 0 0 0 2\n" + "0 0 0 0 0 0 nan\n" + "0 0\n" + zero,
            ["NERO_OK", "NERO_BLOCK limit_joint7", "NERO_BLOCK invalid_input",
             "NERO_BLOCK invalid_input", "NERO_OK"])
        run(table + camera, zero, ["NERO_BLOCK box_2/nero_camera_body"])
        run("", zero, [], startup_error=True)
        run(table + "0 0 0 1 -1 1\n", zero, [], startup_error=True)
    print("scene_guard 离线测试通过，已核对零位、限位、无效输入、障碍物和相机碰撞。")


if __name__ == "__main__":
    main()
