"""Load original A1 kin.py without its unrelated MuJoCo dependency.

The only model constants consumed by kin.py are extracted from the original
model.py AST. Its FK and IK function bodies run unchanged.
"""
import ast
import importlib.util
from pathlib import Path
import sys
import types

import numpy as np


def load_reference(inputs=None):
    if inputs is None:
        from ament_index_python.packages import get_package_share_directory

        inputs = Path(get_package_share_directory("arm4_description")) / "inputs"
    inputs = Path(inputs)
    name = "_arm4_a1_reference"
    parent = types.ModuleType(name)
    parent.__path__ = [str(inputs)]
    sys.modules[name] = parent
    model = types.ModuleType(name + ".model")
    wanted = {"LENGTHS", "LIMITS", "SHOULDER_HEIGHT"}
    for statement in ast.parse((inputs / "model.py").read_text()).body:
        if isinstance(statement, ast.Assign):
            for target in statement.targets:
                if isinstance(target, ast.Name) and target.id in wanted:
                    setattr(model, target.id, eval(
                        compile(ast.Expression(statement.value), str(inputs / "model.py"), "eval"),
                        {"np": np, "__builtins__": {}}))
    sys.modules[model.__name__] = model
    spec = importlib.util.spec_from_file_location(name + ".kin", inputs / "kin.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


NAMES = ("base_yaw", "shoulder_pitch", "elbow_pitch", "wrist_pitch")
