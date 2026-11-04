"""Reference-compatible Isaac Lab entry point; requires an Isaac Lab environment."""
import importlib.util
from pathlib import Path
import sys

_name = '_nero_d435_isaaclab_config'
if _name not in sys.modules:
    _path = Path(__file__).resolve().parents[1] / 'isaac_lab/model_cfg.py'
    _spec = importlib.util.spec_from_file_location(_name, _path)
    _module = importlib.util.module_from_spec(_spec)
    sys.modules[_name] = _module
    try:
        _spec.loader.exec_module(_module)
    except BaseException:
        sys.modules.pop(_name, None)
        raise
else:
    _module = sys.modules[_name]
NERO_D435_CFG = _module.NERO_D435_CFG
symmetric_finger_targets = _module.symmetric_finger_targets
