"""Run as python nero_d435_calibration or python -m nero_d435_calibration."""

import argparse
import json

if __package__:
    from .calibration import base_from_camera, load_calibration, pixel_to_base, point_to_base
else:
    from calibration import base_from_camera, load_calibration, pixel_to_base, point_to_base


def main():
    parser = argparse.ArgumentParser(description="Nero D435 offline RGB localization (pre-rezero)")
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--demo", action="store_true", help="Use synthetic inputs")
    inputs.add_argument("--q", type=float, nargs=7, metavar="RAD", help="joint1 to joint7")
    points = parser.add_mutually_exclusive_group()
    points.add_argument("--point", type=float, nargs=3, metavar=("X_M", "Y_M", "Z_M"))
    points.add_argument("--pixel", type=float, nargs=3, metavar=("U", "V", "COLOR_Z_M"))
    args = parser.parse_args()
    cal = load_calibration()
    if args.demo:
        if args.point or args.pixel:
            parser.error("Use --q for your own point or pixel")
        args.q = cal["joint_compensation"]["center_rad"]
        args.pixel = [800.0, 420.0, 0.4]
    out = {k: cal[k] for k in ("calibration_id", "joint_zero_reference", "base_frame",
                               "camera_frame", "automatic_execution_allowed")}
    out["demo"] = args.demo
    try:
        out["T_base_camera"] = base_from_camera(args.q)
        if args.point:
            out["point_base_m"] = point_to_base(args.q, args.point)
        elif args.pixel:
            out["point_base_m"] = pixel_to_base(args.q, *args.pixel)
        print(json.dumps(out, indent=2, allow_nan=False))
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
