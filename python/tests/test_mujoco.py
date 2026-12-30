"""Headless integration tests for the shipped Terek models."""

import importlib.util
import math
import unittest
from pathlib import Path

import terek

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "requires the optional mujoco package")
class TestMuJoCoExamples(unittest.TestCase):
    def simulate(self, filename, actuators, sensors):
        import mujoco

        model, result = terek.load_with_manifest(EXAMPLES / filename, verify=False)
        if filename != "slider.terek":
            self.assertEqual(model.opt.integrator, mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        self.assertEqual(model.nu, actuators)
        self.assertEqual(model.nsensor, sensors)
        self.assertEqual(
            [model.actuator(i).name for i in range(model.nu)],
            [a["name"] for a in result.manifest["actuators"]],
        )
        self.assertEqual(
            [model.sensor(i).name for i in range(model.nsensor)],
            [s["name"] for s in result.manifest["sensors"]],
        )

        data = mujoco.MjData(model)
        if model.nu:
            data.ctrl[0] = 0.1
        steps = 100
        mujoco.mj_step(model, data, nstep=steps)
        self.assertAlmostEqual(data.time, steps * model.opt.timestep)
        for field in ("qpos", "qvel", "sensordata"):
            self.assertTrue(all(map(math.isfinite, getattr(data, field))), field)
        return model

    def test_quadruped(self):
        self.simulate("quadruped.terek", actuators=8, sensors=18)

    def test_two_link_forward_kinematics(self):
        import mujoco

        for params, a, b in [({}, 0.25, 0.25), ({"shinLen": "19.cm"}, 0.25, 0.19)]:
            model = terek.load(EXAMPLES / "quadruped.terek", params, verify=False)
            data = mujoco.MjData(model)
            # Apply a common displacement and nonidentity torso rotation.
            data.qpos[:7] = [1, -2, 0.7, math.cos(0.3), math.sin(0.3), 0, 0]
            for side in ("fl", "fr"):
                for hip in (-45, 13, 45):
                    for knee in (-120, -68, 0):
                        q = math.radians(knee)
                        data.joint(side + "_hip_pitch").qpos[0] = math.radians(hip)
                        data.joint(side + "_knee_pitch").qpos[0] = q
                        mujoco.mj_forward(model, data)
                        measured = math.dist(data.body(side + "_hip").xpos,
                                             data.site(side + "_foot").xpos)
                        self.assertAlmostEqual(measured, math.sqrt(a*a + b*b + 2*a*b*math.cos(q)),
                                               places=12)

    def test_slider(self):
        self.simulate("slider.terek", actuators=0, sensors=0)

    def test_slider_clearance(self):
        import mujoco

        model = terek.load(EXAMPLES / "slider.terek", {"travelLimit": "65.mm"}, verify=False)
        data = mujoco.MjData(model)
        for mm in (0, 32, 60, 62, 65):
            data.joint("carriage_travel").qpos[0] = mm / 1000
            mujoco.mj_forward(model, data)
            gap = math.dist(data.geom("tip").xpos, data.geom("stop").xpos)
            gap -= model.geom("tip").size[0] + model.geom("stop").size[0]
            self.assertAlmostEqual(gap, (65 - mm) / 1000, places=12)

    def test_multi_agent_swarm(self):
        self.simulate("multi_agent_swarm.terek", actuators=12, sensors=24)

    def test_mounted_arm(self):
        model = self.simulate("mounted_arm.terek", actuators=5, sensors=8)
        for name in ("gripper_left_act", "gripper_right_act"):
            index = model.actuator(name).id
            self.assertTrue(model.actuator_ctrllimited[index])
            self.assertEqual(list(model.actuator_ctrlrange[index]), [-0.03, 0.02])
