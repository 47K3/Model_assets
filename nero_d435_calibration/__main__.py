"""Run as python nero_d435_calibration or python -m nero_d435_calibration."""

import argparse
import json

if __package__:
    from .calibration import __version__, base_from_camera, load_calibration, pixel_to_base, point_to_base
else:
    from calibration import __version__, base_from_camera, load_calibration, pixel_to_base, point_to_base


def main():
    parser = argparse.ArgumentParser(description="Nero D435 offline RGB localization and replay")
    parser.add_argument("--version", action="version", version="nero_d435_calibration " + __version__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--demo", action="store_true", help="Use synthetic inputs")
    inputs.add_argument("--replay", action="store_true", help="Replay the 85 saved RGB observations")
    inputs.add_argument("--q", type=float, nargs=7, metavar="RAD", help="joint1 to joint7")
    points = parser.add_mutually_exclusive_group()
    points.add_argument("--point", type=float, nargs=3, metavar=("X_M", "Y_M", "Z_M"))
    points.add_argument("--pixel", type=float, nargs=3, metavar=("U", "V", "COLOR_Z_M"))
    args = parser.parse_args()
    if args.replay:
        if args.point or args.pixel:
            parser.error("Use --q for your own point or pixel")
        try:
            if __package__:
                from .replay import replay
            else:
                from replay import replay
            print(json.dumps(replay(), indent=2, allow_nan=False))
        except ImportError as exc:
            parser.error(f"复算需要 NumPy、SciPy 和 OpenCV，见 requirements-replay.txt。{exc}")
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        return
    cal = load_calibration()
    if args.demo:
        if args.point or args.pixel:
            parser.error("Use --q for your own point or pixel")
        args.q = cal["joint_compensation"]["center_rad"]
        args.pixel = [800.0, 420.0, 0.4]
    out = {k: cal[k] for k in ("calibration_id", "joint_zero_reference", "base_frame",
                               "camera_frame", "automatic_execution_allowed",
                               "post_rezero_verified", "hand_eye_validated", "calibration_acceptance")}
    out["package_version"] = __version__
    out["evaluation_mode"] = cal["validation"]["evaluation_mode"]
    out["absolute_accuracy_verified"] = cal["absolute_accuracy_verified"]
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
