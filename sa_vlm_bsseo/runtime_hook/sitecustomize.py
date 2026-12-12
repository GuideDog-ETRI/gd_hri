import os, ctypes
from pathlib import Path
from tensorrt_edgellm._native.load import load_runtime_from_path
load_runtime_from_path(Path(os.environ["SAVLM_RUNTIME"]))
ctypes.CDLL(os.environ["EDGELLM_PLUGIN_PATH"],mode=ctypes.RTLD_GLOBAL)
