"""Regression tests for the compiler and the command-line interface."""
import io
import json
import tempfile
import unittest
import xml.etree.ElementTree as ET
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

import terek
from terek.cli import main

FIXTURES = Path(__file__).resolve().parent / "fixtures"
EXAMPLES = FIXTURES.parents[2] / "examples"


class CompilerTests(unittest.TestCase):
    def test_source_extension(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "robot.txt")
            path.write_text('Model("robot") {}')
            with self.assertRaisesRegex(terek.TerekCompileError, r"expected a \.terek"):
                terek.compile_file(path)
            with self.assertRaisesRegex(terek.TerekCompileError, r"expected a \.terek"):
                terek.compile_str('import "robot.txt"', base_dir=folder)

    def test_reference_models(self):
        # Keep the reference MJCF independent of the compiler under test.
        for name in ("quadruped", "multi_agent_swarm", "mounted_arm"):
            with self.subTest(name=name):
                path = EXAMPLES / (name + ".terek")
                result = terek.compile_file(path, verify=False)
                expected = (FIXTURES / (name + ".xml")).read_text(encoding="utf-8")
                self.assertEqual(result.xml, expected)
                root = ET.fromstring(expected)
                self.assertEqual(result.manifest["model"], name)
                self.assertEqual(result.manifest["bodies"], [e.get("name") for e in root.iter("body")])
                self.assertEqual(result.manifest["joints"],
                                 [e.get("name") for e in root.find("worldbody").iter()
                                  if e.tag in ("joint", "freejoint")])
                for key, index in (("actuator", "ctrl_index"), ("sensor", "sensor_index")):
                    entries = result.manifest[key + "s"]
                    self.assertEqual(len(entries), len(root.find(key)))
                    for i, elem in enumerate(root.find(key)):
                        self.assertEqual(entries[i][index], i)
                        self.assertEqual(entries[i]["name"], elem.get("name"))
                        self.assertEqual(entries[i]["kind"], elem.tag)
                        self.assertEqual(entries[i]["target"], elem.get("joint") or elem.get("site"))
                self.assertTrue(result.source_map)
                self.assertTrue(all(e["line"] >= 1 and e["col"] >= 1 and e["file"] == str(path)
                                    for e in result.source_map))

    def test_quadruped_expansion(self):
        r = terek.compile_file(EXAMPLES / "quadruped.terek", {"thighLen": "40.cm"}, verify=False)
        tree = ET.fromstring(r.xml)
        self.assertEqual(tree.find(".//body[@name='fr_hip']").get("pos"), "0.24 -0.14 0")
        self.assertEqual(tree.find(".//body[@name='fl_hip']/geom").get("size"), "0.03 0.2")
        self.assertEqual(len(tree.findall("contact/exclude")), 4)
        self.assertEqual(len(tree.findall("contact/pair")), 4)
        self.assertEqual(r.manifest["actuators"][0]["ctrl_range"], [-1, 1])
        src = next(e for e in r.source_map if e["mjcf_name"] == "fl_hip_pitch_motor")
        self.assertEqual(src["scope_path"], "fl")
        line = Path(src["file"]).read_text().splitlines()[src["line"] - 1]
        self.assertTrue(line[src["col"] - 1:].startswith(".motor("))

    def test_mounted_subtree(self):
        r = terek.compile_file(EXAMPLES / "mounted_arm.terek")
        palm = ET.fromstring(r.xml).find(".//body[@name='elbow']/body[@name='gripper_palm']")
        self.assertEqual(palm.get("pos"), "0 0 0.272")
        self.assertIn(str(EXAMPLES / "assets/simple_gripper.xml"), r.dependencies)

    def test_swarm_overrides(self):
        r = terek.compile_file(EXAMPLES / "multi_agent_swarm.terek", {"count": 8, "seed": 7})
        self.assertEqual(len(r.manifest["bodies"]), 24)
        self.assertEqual(len(r.manifest["actuators"]), 16)
        self.assertIn(str(EXAMPLES / "swarm_specs.csv"), r.dependencies)

    def test_integrator_spelling(self):
        for alias, expected in [("implicitFast", "implicitfast"), ("implicitfast", "implicitfast"),
                                ("RK4", "RK4")]:
            result = terek.compile_str(f'Option(integrator: .{alias})')
            self.assertEqual(ET.fromstring(result.xml).find("option").get("integrator"), expected)

    def test_explicit_actuator_flags(self):
        with tempfile.TemporaryDirectory() as folder:
            Path(folder, "motor.xml").write_text("""
                <mujoco>
                  <worldbody><body name="wheel"><joint name="j"/></body></worldbody>
                  <actuator><motor name="m" joint="j" ctrlrange="-1 1" ctrllimited="false"
                             forcerange="-2 2" forcelimited="auto"/></actuator>
                </mujoco>""")
            result = terek.compile_str('World { ImportMJCF("motor.xml") }', base_dir=folder)
            motor = ET.fromstring(result.xml).find("actuator/motor")
            self.assertEqual(motor.get("ctrllimited"), "false")
            self.assertEqual(motor.get("forcelimited"), "auto")
            self.assertEqual(motor.get("forcerange"), "-2 2")
            self.assertEqual(motor.get("ctrlrange"), "-1 1")

    def test_compile_errors(self):
        for src, message in [
            ('Body("a") {} Body("a") {}', "duplicate body.*prefix"),
            ('Body("b") { HingeJoint("j").range(1.deg ... -1.deg) }', "invalid range"),
            ('Body("b") { SlideJoint("j").range(0.deg ... 1.deg) }', "unit mismatch"),
            ('Body("b") { HingeJoint("j", axis: [0, 0, 0]) }', "zero-length"),
            ('Box(size: [1, -1, 2])', "non-positive"),
            ('Sphere(radius: 1.kg)', "unit mismatch"),
            ('Motor(joint: "missing")', "unknown joint"),
            ('World {', "expected"),
            ('let a = 1 / 0', "division by zero"),
            ('let a = bad(1)', "unknown function"),
        ]:
            with self.subTest(src=src):
                with self.assertRaisesRegex(terek.TerekCompileError, message):
                    terek.compile_str(src, name="bad.terek")

    def test_imports_data_control_flow_and_interpolation(self):
        with tempfile.TemporaryDirectory() as folder:
            part = Path(folder, "parts")
            part.mkdir()
            (part / "cfg.json").write_text('{"r": 3}')
            (part / "ball.terek").write_text(r'''
                /* outer /* inner */ */
                fn radius(x: Int) -> Length { return (x * 2).cm }
                component Ball(i: Int, enabled: Bool = true) {
                    let cfg = load_json("cfg.json")
                    if enabled {
                        Body("ball_\(i)") {
                            match i {
                                0 => Sphere(radius: radius(cfg.r))
                                _ => Sphere(radius: 1.cm)
                            }
                        }
                    }
                }
            ''')
            out = terek.compile_str('''
                import "parts/ball.terek"
                World { for i in 0...1 { Ball(i: i) } }
            ''', base_dir=folder)
            self.assertEqual(out.manifest["bodies"], ["ball_0", "ball_1"])
            self.assertEqual([g.get("size") for g in ET.fromstring(out.xml).iter("geom")],
                             ["0.06", "0.01"])
            self.assertEqual(len(out.dependencies), 2)
            (part / "ball.terek").write_text('import "ball.terek"')
            with self.assertRaisesRegex(terek.TerekCompileError, "cyclic import"):
                terek.compile_file(part / "ball.terek")

    def test_urdf(self):
        with tempfile.TemporaryDirectory() as folder:
            Path(folder, "demo.urdf").write_text("""
                <robot name="slide">
                  <link name="base"/>
                  <link name="tip"><collision><geometry><box size="1 2 3"/></geometry></collision></link>
                  <joint name="j" type="prismatic">
                    <parent link="base"/><child link="tip"/>
                    <axis xyz="0 1 0"/><limit lower="0" upper="0.1"/>
                  </joint>
                </robot>""")
            out = terek.compile_str('ImportURDF("demo.urdf", prefix: "robot_")', base_dir=folder)
            self.assertEqual(out.manifest["joints"], ["robot_j"])
            root = ET.fromstring(out.xml)
            self.assertEqual(root.find(".//joint").get("type"), "slide")
            self.assertEqual(root.find(".//geom").get("size"), "0.5 1 1.5")

    def test_mirrored_handles_across_sections(self):
        result = terek.compile_str("""
            component Arm {
                Body("arm") {
                    HingeJoint("turn", axis: .x)
                    SlideJoint("slide", axis: .y)
                    Mount("socket").at(y: 10.cm)
                }
            }
            Model("test") {
                World {
                    let part = Arm().prefix("right").mirrored(.y)
                    let tip = Body("tip") {}.mountedAt(part.arm.socket)
                }
                Contacts { ExcludeContact(part.arm.name, tip) }
                Actuators { Motor(joint: part.arm.turn, gear: 10) }
            }
        """)
        root = ET.fromstring(result.xml)
        self.assertEqual(root.find(".//body[@name='tip']").get("pos"), "0 -0.1 0")
        self.assertEqual(root.find(".//joint[@name='right_arm_turn']").get("axis"), "-1 0 0")
        self.assertEqual(root.find(".//joint[@name='right_arm_slide']").get("axis"), "0 -1 0")
        self.assertEqual(root.find("contact/exclude").get("body1"), "right_arm")
        self.assertEqual(result.manifest["actuators"][0]["target"], "right_arm_turn")

    def test_cli(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stderr(io.StringIO()):
            path = str(EXAMPLES / "multi_agent_swarm.terek")
            xml, manifest, mapping = [Path(folder, name) for name in ("a.xml", "b.json", "c.json")]
            self.assertEqual(main(["build", path, "--param", "count=2", "-o", str(xml),
                                   "--manifest", str(manifest), "--source-map", str(mapping)]), 0)
            self.assertEqual(len(ET.parse(xml).findall("actuator/velocity")), 4)
            self.assertEqual(len(json.loads(manifest.read_text())["actuators"]), 4)
            self.assertTrue(json.loads(mapping.read_text()))
            with redirect_stdout(io.StringIO()) as output:
                self.assertEqual(main(["inspect", path]), 0)
                self.assertIn("swarm_specs.csv", output.getvalue())
            self.assertEqual(main(["check", str(Path(folder, "missing.terek"))]), 1)
