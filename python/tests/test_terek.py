import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import terek
from terek.viewer import run_preview

REPO_ROOT = Path(__file__).resolve().parents[2]
EXAMPLES = REPO_ROOT / "examples"


class TestTerekPython(unittest.TestCase):
    def test_compile_quadruped(self):
        res = terek.compile_file(EXAMPLES / "quadruped.terek", verify=False)
        root = ET.fromstring(res.xml)
        self.assertEqual(root.tag, "mujoco")
        self.assertEqual(root.attrib["model"], "quadruped")
        self.assertEqual(len(res.manifest["bodies"]), 9)
        self.assertEqual(len(res.manifest["actuators"]), 8)
        self.assertGreater(len(res.source_map), 0)

    def test_compile_swarm_with_params(self):
        res1 = terek.compile_file(EXAMPLES / "multi_agent_swarm.terek", params={"count": 5, "seed": 123})
        res2 = terek.compile_file(EXAMPLES / "multi_agent_swarm.terek", params={"count": 5, "seed": 123})
        res3 = terek.compile_file(EXAMPLES / "multi_agent_swarm.terek", params={"count": 5, "seed": 456})
        self.assertEqual(res1.xml, res2.xml)
        self.assertNotEqual(res1.xml, res3.xml)
        self.assertEqual(len(res1.manifest["bodies"]), 15)  # 5 * (chassis + 2 wheels)
        ET.fromstring(res1.xml)

    def test_compile_str(self):
        src = """
        param r: Length = 10.cm
        Model("inline") {
            World {
                Body("ball") {
                    FreeJoint()
                    Sphere(radius: r).mass(1.kg)
                }.at(z: 0.5.m)
            }
        }
        """
        res = terek.compile_str(src, name="inline.terek", params={"r": "25.cm"})
        root = ET.fromstring(res.xml)
        self.assertEqual(root.attrib["model"], "inline")
        self.assertIn('size="0.25"', res.xml)

    def test_compile_error_raises(self):
        with self.assertRaises(terek.TerekCompileError) as ctx:
            terek.compile_str("let x = 1.m + 2.deg\nModel(\"e\") { World {} }")
        self.assertIn("unit mismatch", ctx.exception.diagnostics)

    def test_viewer_dry_run(self):
        code = run_preview(EXAMPLES / "mounted_arm.terek", dry_run=True)
        self.assertEqual(code, 0)


if __name__ == "__main__":
    unittest.main()
