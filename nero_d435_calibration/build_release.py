"""Build a self-contained release ZIP using only the Python standard library."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

if __package__:
    from .calibration import __version__
else:
    from calibration import __version__


PACKAGE = "nero_d435_calibration"
ROOT = Path(__file__).resolve().parent
FILES = (
    "__init__.py", "__main__.py", "calibration.py", "camera_calibration.json",
    "base_to_flange.urdf", "NERO_MIT_LICENSE.txt", "README.md", "replay.py",
    "observations_20261222.json", "requirements-replay.txt",
)


def build(directory):
    target = Path(directory) / f"{PACKAGE}-{__version__}.zip"
    launcher = f"from {PACKAGE}.__main__ import main\nmain()\n".encode()
    with ZipFile(target, "x") as archive:
        archive.writestr(ZipInfo("__main__.py"), launcher, compress_type=ZIP_DEFLATED)
        for name in FILES:
            content = (ROOT / name).read_bytes().replace(b"\r\n", b"\n")
            archive.writestr(ZipInfo(f"{PACKAGE}/{name}"), content, compress_type=ZIP_DEFLATED)
    return target


if __name__ == "__main__":
    print(build(Path.cwd()))
