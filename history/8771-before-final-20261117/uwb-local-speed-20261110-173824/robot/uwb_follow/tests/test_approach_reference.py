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

    def test_timed_plan_matches_reference_assignments_and_configuration(self):
        import re
        import math
        from m20_follow.approach_turn import turn_plan
        root = Path(__file__).resolve().parents[3] / "algorithms/m20s_approach"
        if not root.exists():
            self.skipTest("reference source is compared in the repository checkout")
        text = (root/"config/M20.yaml").read_text(encoding="utf-8")
        names = ("rotate_speed_max_rad", "rotate_speed_tatio", "rotate_min_angle_rad",
                 "rotate_max_angle_rad", "rotate_yaw_angle_ratio")
        config = {k: float(re.search(r"^"+k+r":\s*([0-9.]+)", text, re.M)[1]) for k in names}
        driver = next(n for n in ast.parse((root/"py_script/M20/robot_control_with_axis_cmd.py").read_text(encoding="utf-8")).body
                      if isinstance(n, ast.ClassDef) and n.name == "robotControl")
        turn = next(n for n in driver.body if isinstance(n, ast.FunctionDef) and n.name == "turn_a_angle_rad")
        selected = ("max_rad_s", "speed_ratio", "target_rad_s", "yaw_ratio", "min_rad", "max_rad", "yaw_gain", "dura_time")
        statements = [copy.deepcopy(n) for n in turn.body if (isinstance(n, ast.Assign)
                      and isinstance(n.targets[0], ast.Name) and n.targets[0].id in selected)
                      or (isinstance(n, ast.If) and isinstance(n.test, ast.Name) and n.test.id == "clamp")]
        code = compile(ast.fix_missing_locations(ast.Module(body=statements, type_ignores=[])), "reference-turn", "exec")
        for angle in (-90, -30, -6, 6, 30, 90):
            env = {"self": SimpleNamespace(config=config), "angle_rad": math.radians(angle), "clamp": True}
            exec(code, env)
            p = turn_plan(angle)
            self.assertEqual(p["yaw_fraction"], env["yaw_ratio"])
            self.assertAlmostEqual(p["duration_s"], env["dura_time"])
            self.assertAlmostEqual(abs(math.radians(p["planned_angle_deg"])), env["abs_rad"])

    def test_signed_yaw_calculation_matches_reference_source_and_config(self):
        import re
        import math
        from m20_follow.straight_test import reference_yaw_fraction
        root = Path(__file__).resolve().parents[3] / "algorithms/m20s_approach"
        if not root.exists():
            self.skipTest("reference source is compared in the repository checkout")
        config = (root/"config/M20.yaml").read_text(encoding="utf-8")
        ratio = float(re.search(r"^rotate_speed_tatio:\s*([0-9.]+)", config, re.M)[1])
        source = ast.parse((root/"py_script/M20/robot_control_with_axis_cmd.py").read_text(encoding="utf-8"))
        driver = next(n for n in source.body if isinstance(n, ast.ClassDef) and n.name == "robotControl")
        turn = next(n for n in driver.body if isinstance(n, ast.FunctionDef) and n.name == "turn_a_angle_rad")
        statements = [copy.deepcopy(n) for n in turn.body if isinstance(n, ast.Assign)
                      and isinstance(n.targets[0], ast.Name) and n.targets[0].id in ("speed_ratio", "yaw_ratio")]
        code = compile(ast.fix_missing_locations(ast.Module(body=statements, type_ignores=[])), "reference-yaw", "exec")
        for angle in (-70, -30, -10, 10, 30, 70):
            env = {"self": SimpleNamespace(config={"rotate_speed_tatio": ratio}), "angle_rad": math.radians(angle)}
            exec(code, env)
            self.assertEqual(reference_yaw_fraction(angle), env["yaw_ratio"])
