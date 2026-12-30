<h1 align="center">
  <img src="assets/terek.svg" width="120" height="120" alt="Terek sandpiper with an articulated leg"><br>
  Terek
</h1>

<p align="center">A declarative language for robotics.</p>

<p align="center">
  <a href="examples">Examples</a> ·
  <a href="SPEC.md">Language specification</a> ·
  <a href="LEAN_VERIFICATION.md">Lean verification</a>
</p>

Terek compiles a robot description into MuJoCo XML. Define the mechanism,
its controls, and the geometric guarantees you want to check in one
`.terek` file. Use the generated model directly in Python or export it
for an existing simulation pipeline.

## A slider with 5 mm of clearance

A carriage moves toward a fixed stop. The `Verify` block asks whether the
two surfaces stay at least 5 mm apart throughout the joint's travel.

```swift
param travelLimit: Length = 60.mm

Model("slider") {
    World {
        let stop = Sphere(radius: 20.mm).name("stop").at(x: 100.mm)
        let carriage = Body("carriage") {
            SlideJoint("travel", axis: .x).range(0.mm ... travelLimit)
            Sphere(radius: 15.mm).name("tip")
        }
    }

    Verify {
        ForAll(limits(carriage.travel)) {
            assert(clearance(carriage.tip, stop) >= 5.mm)
        }
    }
}
```

At 60 mm of travel, the gap is exactly 5 mm. Increase the limit to 65 mm
and Lean confirms a counterexample at 62 mm, where only 3 mm remain.

## Quick start

The alpha compiler runs on Python 3.9+ with only the standard library.
The language and Python API may change before the stable release.

Install from the repository root.

```sh
python -m pip install .
terek build examples/slider.terek -o slider.xml
terek inspect examples/quadruped.terek
```

For simulation and live reload, install the MuJoCo extra.

```sh
python -m pip install '.[mujoco]'
terek preview examples/quadruped.terek
```

On macOS, launch the viewer with
`mjpython -m terek preview examples/quadruped.terek`.

## Simulate in Python

```python
import mujoco
import terek

model, result = terek.load_with_manifest("examples/quadruped.terek")
data = mujoco.MjData(model)
motor = result.manifest["actuators"][0]
data.ctrl[motor["ctrl_index"]] = 0.1
mujoco.mj_step(model, data, nstep=100)
print(data.time, data.qpos)
```

## Check a guarantee

[Set up Lean 4 and Mathlib](LEAN_VERIFICATION.md#setup) to check claims
about the ideal geometry in the source model. Compilation works without
Lean. Background checks report warnings after the build. Use `--no-verify`
or `verify=False` to skip them.

```sh
terek verify examples/slider.terek
terek verify examples/slider.terek --param travelLimit=65.mm --json
```

The first command returns `VERIFIED`. The second returns `VIOLATED` with
the checked joint position and clearance. Claims that the backend cannot
resolve return `UNKNOWN`. Successful proofs are cached per claim.
Use `--no-cache` for a fresh check.

## Examples

| Model | What to explore |
| --- | --- |
| [Quadruped](examples/quadruped.terek) | Mirrored legs, actuators, an IMU, and a hip-to-foot distance bound |
| [Mounted arm](examples/mounted_arm.terek) | An existing MJCF gripper attached to a wrist |
| [Swarm](examples/multi_agent_swarm.terek) | Rover populations generated from CSV data and a random seed |
| [Slider](examples/slider.terek) | Clearance over a continuous joint range |

## Development

```sh
python -m pip install -e '.[mujoco]'
python -m unittest discover -s python/tests -v
```

Set `TEREK_TEST_LEAN=1` after Lean setup to include kernel checks.

---

Named for the Terek sandpiper, following Swift's bird-naming tradition. · [MIT license](LICENSE)
