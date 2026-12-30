# Terek

**A declarative language for robotics.**

Terek turns a robot description into MuJoCo XML. Define bodies, joints,
actuators and sensors with physical units in a `.terek` file. The Python
compiler also returns a control manifest and a map back to the source.

This is an alpha release. Syntax and APIs may change.

## Install

```sh
python -m pip install --pre terek
```

The compiler uses the Python standard library. For simulation and live
preview, install `python -m pip install --pre "terek[mujoco]"`.

## Try it

Save this model as `arm.terek`.

```text
Model("arm") {
    World {
        Body("link") {
            HingeJoint("pitch", axis: .y).range(-90.deg ... 90.deg)
            Capsule(radius: 2.cm, length: 25.cm).at(z: -12.5.cm)
        }.at(z: 50.cm)
    }
}
```

```sh
terek check arm.terek
terek build arm.terek -o arm.xml
```

Or compile the same file from Python.

```python
import terek

result = terek.compile_file("arm.terek")
print(result.xml)
```

The optional Lean 4 backend checks geometric claims over continuous joint
ranges. The [quadruped example](https://github.com/yqoe/terek/blob/main/examples/quadruped.terek)
proves a minimum hip-to-foot distance throughout the declared knee range.
The proof covers ideal source geometry. It does not establish hardware safety.

[Examples](https://github.com/yqoe/terek/tree/main/examples) ·
[Language specification](https://github.com/yqoe/terek/blob/main/SPEC.md) ·
[Lean setup](https://github.com/yqoe/terek/blob/main/LEAN_VERIFICATION.md#setup)
