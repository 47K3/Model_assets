"""用独立参考点检验三维误差。所有坐标都在同一基座系，单位为 mm。

ref 为独立测得的参考点，test 为待检点。同一文件只检验一种待检量。
ref_bound_mm 是参考点三维位置误差的上界，不能直接填标准差。未知时留空。
退出码 0 表示所有受检样本满足保守判据，1 表示有超限，2 表示输入错误，
3 表示标称值均在限内，但缺少部分或全部参考误差上界。
"""

import argparse
import csv
from decimal import Decimal, DecimalException
from pathlib import Path

HEADER = "id,ref_x_mm,ref_y_mm,ref_z_mm,test_x_mm,test_y_mm,test_z_mm,ref_bound_mm".split(",")
LIMIT = Decimal("3")


def read_points(path):
    points = {}
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = csv.reader(f, strict=True)
        header = next(rows, None)
        if header not in (HEADER, HEADER[:-1]):
            raise ValueError("表头应与 points_template.csv 一致，最后一列可省略")
        for row in rows:
            if not row:
                continue
            if len(row) != len(header):
                raise ValueError(f"第 {rows.line_num} 行列数与表头不符")
            key, *data = (s.strip() for s in row)
            if not key or not key.isprintable() or key in points:
                raise ValueError(f"第 {rows.line_num} 行编号为空、含控制字符或重复")
            try:
                coords = [Decimal(v) for v in data[:6]]
                bound = Decimal(data[6]) if len(data) == 7 and data[6] else None
                if not all(v.is_finite() for v in coords):
                    raise DecimalException
                if bound is not None and (not bound.is_finite() or bound < 0):
                    raise DecimalException
                squared = sum((a - b) ** 2 for a, b in zip(coords[:3], coords[3:]))
                points[key] = (squared.sqrt(), bound)
            except DecimalException:
                raise ValueError(f"第 {rows.line_num} 行需填有限数值，参考上界须非负或留空") from None
    if not points:
        raise ValueError("没有数据行，请填入独立测量结果")
    return points


def verify(points):
    errors = {k: e for k, (e, _) in points.items()}
    n = len(errors)
    worst = max(errors, key=errors.get)
    rms = (sum(e * e for e in errors.values()) / n).sqrt()
    print(f"共 {n} 个样本，三维距离均值 {sum(errors.values()) / n:.6f} mm，RMS {rms:.6f} mm")
    print(f"最大误差 {errors[worst]:.6f} mm，最差编号 {worst!r}")
    nominal_bad = [k for k, e in errors.items() if e > LIMIT]
    guarded = {k: e + u for k, (e, u) in points.items() if u is not None}
    guarded_bad = [k for k, upper in guarded.items() if upper > LIMIT]
    print(f"标称误差超过 3 mm 的编号 {nominal_bad or '无'}")
    if guarded:
        print(f"误差加参考上界的最大值 {max(guarded.values()):.6f} mm，超过 3 mm 的编号 {guarded_bad or '无'}")
    missing = [k for k in points if k not in guarded]
    if missing:
        print(f"以下编号缺少参考上界，仅报告标称结果 {missing}")
    print("判据适用于本次受检点，不能保证整个工作空间的精度。")
    if nominal_bad or guarded_bad:
        print("存在标称超限或未满足保守判据的样本。")
        return 1
    if missing:
        print("标称误差均在限内，无法确认全部样本通过保守判据。")
        return 3
    print("本次全部受检点满足三维误差加参考上界 ≤ 3 mm。")
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="UTF-8 格式的独立测量文件")
    args = parser.parse_args()
    try:
        raise SystemExit(verify(read_points(args.csv)))
    except (OSError, ValueError, csv.Error, DecimalException) as exc:
        parser.error(f"无法验证文件，{exc}")
