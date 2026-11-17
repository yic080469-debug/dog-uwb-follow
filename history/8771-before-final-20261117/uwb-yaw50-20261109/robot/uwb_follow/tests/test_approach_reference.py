"""Compare the reference driver's wire contract without importing its app.

Execute only its pure header and axis formatting methods with a capture sink.
This does not construct a driver, connect a socket or run motion code.
"""
import ast
import copy
import struct
import unittest
from pathlib import Path
from types import SimpleNamespace

from m20_follow.transport import AXIS, MODE, encode


class ApproachReferenceTest(unittest.TestCase):
    def test_axis_items_header_and_mode_match_approach_driver(self):
        reference = (Path(__file__).resolve().parents[3] / "algorithms/m20s_approach/"
                     "py_script/M20/robot_control_with_axis_cmd.py")
        if not reference.exists():
            self.skipTest("reference source is compared in the repository checkout")
        driver = next(n for n in ast.parse(reference.read_text(encoding="utf-8")).body
                      if isinstance(n, ast.ClassDef) and n.name == "robotControl")
        constants = {n.targets[0].id: ast.literal_eval(n.value) for n in driver.body
                     if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)}
        self.assertEqual(AXIS, (constants["TYPE_MOTION_CTRL"], constants["CMD_AXIS_CTRL"]))
        self.assertEqual(MODE, (constants["TYPE_USAGE_MODE"], constants["CMD_USAGE_MODE"]))
        self.assertEqual(constants["MODE_ASSIST"], 2)
        methods = [copy.deepcopy(n) for n in driver.body if isinstance(n, ast.FunctionDef)
                   and n.name in ("_create_header", "_motion_control")]
        for method in methods:
            method.returns = None
            for arg in method.args.args:
                arg.annotation = None
        namespace = {"struct": struct}
        exec(compile(ast.fix_missing_locations(ast.Module(body=methods, type_ignores=[])),
                     str(reference), "exec"), namespace)
        packets = []
        owner = SimpleNamespace(msg_id=7, TYPE_MOTION_CTRL=AXIS[0], CMD_AXIS_CTRL=AXIS[1],
            _send_single_command_with_json=lambda *args: packets.append(args) or True)
        for yaw in (.5, -.5, 0.):
            self.assertTrue(namespace["_motion_control"](owner, (.3, 0, 0, 0, 0, yaw)))
            kind, command, items = packets[-1]
            self.assertEqual(items, {"X": .3, "Y": 0., "Z": 0., "Roll": 0., "Pitch": 0., "Yaw": yaw})
            frame = encode(kind, command, items, 7)
            owner.msg_id = 7
            self.assertEqual(namespace["_create_header"](owner, len(frame)-16), frame[:16])
