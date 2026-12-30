# Terek Language Specification & Architecture (v0.4)

**Terek** (`.terek`) is a declarative language for robotics. Its Python compiler turns a nested model with physical units, typed handles and reusable components into MuJoCo MJCF XML.

---

## 1. Vision & Design Principles

1. **Declarative, Readable Trees**: Kinematic trees mirror the visual nesting of SwiftUI blocks, with chained `.modifier(...)` calls attached directly to nodes.
2. **End Split-Brain MJCF**: Actuators (`.motor()`, `.positionControl()`, `.velocityControl()`) and sensors (`.encoder()`, `.touchSensor()`, `.imu()`, etc.) are declared right alongside the joint/site/body they belong to. The compiler lifts them into `<actuator>` and `<sensor>` in deterministic traversal order and emits a control manifest JSON with exact indices.
3. **Pure & Deterministic**: No arbitrary side effects or hidden global state. Read-only data loading (`load_csv`, `load_json`) and explicit seeded randomness (`rng(seed)`) make builds 100% reproducible and safe for instant live reload.
4. **Zero-Lock-In Interoperability**: Compiles to clean, human-readable MJCF XML compatible with MuJoCo Python, C++, MJX/JAX, and the native viewer. Existing MJCF/URDF assets can be mounted directly (`ImportMJCF`, `ImportURDF`), and `.raw(...)` passes any arbitrary MuJoCo XML attribute straight through.
5. **Compile-Time Safety**: The evaluator and model validator use SI-normalized units and reject mistakes like `45.deg + 1.m`, duplicate names, non-positive geometry dimensions, and inverted joint ranges with source-line diagnostics before MuJoCo ever runs.

---

## 2. Lexical Grammar

- **File extension**: `.terek` (UTF-8)
- **Comments**: `// line comment` and `/* block comment */` (nestable)
- **Identifiers**: `[A-Za-z_][A-Za-z0-9_]*`
- **Keywords**: `let`, `param`, `fn`, `component`, `style`, `import`, `for`, `in`, `if`, `else`, `match`, `return`, `true`, `false`
- **Numbers**: Integers (`42`) and floats (`0.25`, `1.5e-3`). Numeric literals and parenthesized expressions support postfix unit conversions (e.g., `45.deg`, `25.cm`, `(a + b).mm`, `500.g`, `2.ms`).
- **Strings**: Double-quoted with escapes (`\n`, `\t`, `\"`, `\\`) and Swift-style interpolation: `"agent_\(i)_\(role)"`.
- **Colors**: Hex literals `#rgb`, `#rrggbb`, `#rrggbbaa` normalized to RGBA floats `[0..1]`.
- **Ranges**: Inclusive `a...b` and half-open `a..<b`.
- **Enum shorthand**: `.y`, `.x`, `.z`, `.implicitFast`, `.carbon` evaluate to enum tags.
- **Operators**: `=`, `==`, `!=`, `<`, `<=`, `>`, `>=`, `&&`, `||`, `!`, `+`, `-`, `*`, `/`, `%`, `? :`, `->`, `=>`.

---

## 3. Types & Dimensional Physical Units

Terek checks optional type annotations on `let`, `param`, `fn`, and `component` during evaluation. Only executed branches are checked.

| Type | Description |
|---|---|
| `Int` | Python integer |
| `Float` | 64-bit floating-point scalar |
| `Bool` | `true` / `false` |
| `String` | UTF-8 text |
| `Vec2` / `Vec3` / `Vec4` | Numeric vectors written `[x, y, z]` |
| `Color` | RGBA vector (`#3388ff` or `[r, g, b, a]`) |
| `List<T>` | Ordered sequence |
| `Record` | Key-value map (`{ a: 1, b: "x" }`) |
| `Rng` | Deterministic SplitMix64 generator |
| `Handle` | Typed reference to an instantiated component, body, joint, site, or mount |
| `TagRef` | Group reference returned by `tag("name")` |

### Dimensional Units (Normalized to SI)

| Dimension | Suffixes | SI Canonical Unit |
|---|---|---|
| `Length` | `.m`, `.cm`, `.mm` | meters (`m`) |
| `Angle` | `.rad`, `.deg` | radians (`rad`) |
| `Mass` | `.kg`, `.g` | kilograms (`kg`) |
| `Time` | `.s`, `.ms` | seconds (`s`) |
| `Force` | `.N` | newtons (`N`) |
| `Torque` | `.Nm` | newton-meters (`N·m`) |

Rules:
- `a + b` and `a - b` require identical dimensions (or both scalar). `45.deg + 1.m` is a compile error.
- `a * scalar` and `a / scalar` preserve `a`'s dimension.
- `a / b` when both share a dimension produces a dimensionless `Float` ratio.
- Bare numeric literals coerce to the expected dimension at MJCF boundaries (e.g., `.at(z: 0.5)` is `0.5 m`), while explicit unit values are validated against the attribute's expected dimension (e.g., `.range(-45.deg ... 45.deg)` accepts `Angle` or bare radians, never `Length`).

---

## 4. Top-Level Declarations & Modules

### `import`
```swift
import "parts/leg.terek"
```
Paths resolve relative to the importing file. Cycles are rejected at compile time. All imported files are recorded in `CompileResult.dependencies` for live reload.

### `param`
```swift
param legLength: Length = 25.cm
param agentCount: Int = 6
param seed: Int = 42
```
Parameters can be overridden at compile time via CLI `--param legLength=0.3` or Python `params={"legLength": "0.3"}` (accepts values with units too, e.g., `legLength=30.cm`).

### Declarations

Component names begin with an uppercase letter. Function names begin with a lowercase letter. Model sections share a scope, so a handle defined in `World` can be referenced in `Contacts`.
- `let`: immutable binding (`let x = 25.cm`).
- `fn`: pure function returning a value (`fn footOffset(l: Float) -> Float { return -l }`).
- `component`: reusable declarative subtree returning a `Handle` containing child handles keyed by their local names.
- `style`: reusable MJCF `<default class="...">` bundle applied via `.style("name")`.
- `Model("name") { ... }`: root model definition.

---

## 5. Data Loading & Deterministic Randomness

Designed specifically for parametric studies and multi-agent simulation without generating dozens of files:

```swift
let specs = load_csv("swarm_specs.csv")      // List<Record> with auto-coerced Int/Float/Bool
let cfg = load_json("arena_config.json")     // Value (Record/List/scalars)
let r = rng(seed)

for i in 0..<agentCount {
    let agentRng = r.fork(i)
    let spec = specs[i % len(specs)]
    let x = agentRng.uniform(-3.0, 3.0)
    let color = agentRng.choice([#e74c3c, #3498db, #2ecc71])
    Rover(spec: spec, color: color)
        .prefix("agent_\(i)")
        .at(x: x, y: agentRng.uniform(-3.0, 3.0), z: 0.15)
}
```

- `load_csv(path)` / `load_json(path)` are strictly read-only, resolve relative to the calling `.terek` file, and register the file in `dependencies` so editing a CSV triggers live reload.
- `rng(seed)` uses **SplitMix64**. Methods: `.uniform(min, max)`, `.int(min, max)` (inclusive min, exclusive max), `.choice(list)`, `.fork(key)`.

---

## 6. Kinematic Tree, Geometry & Spatial Conventions

Terek emits `<compiler angle="radian" coordinate="local"/>`.

### Geometry Sizing Conversions
| Terek Node | Parameter Convention | Emitted MJCF |
|---|---|---|
| `Box(size: [w, d, h])` | **Full dimensions** | `<geom type="box" size="w/2 d/2 h/2"/>` |
| `Capsule(radius: r, length: l)` | Radius + **full cylinder length** | `<geom type="capsule" size="r l/2"/>` |
| `Cylinder(radius: r, length: l)` | Radius + **full length** | `<geom type="cylinder" size="r l/2"/>` |
| `Sphere(radius: r)` | Radius | `<geom type="sphere" size="r"/>` |
| `Plane(size: [sx, sy, spacing])` | Size | `<geom type="plane" size="sx sy spacing"/>` |
| `Mesh("part.stl", scale: [...])` | File path relative to `.terek` | Auto-registers `<mesh>` in `<asset>` |

### Spatial Modifiers
- `.at(x:, y:, z:)` or `.at([x, y, z])` — sets local `pos`.
- `.rotate(x:, y:, z:)` or `.euler([x, y, z])` — sets local `euler` (radians).
- `.quat([w, x, y, z])` — sets local `quat`.
- **Named Mounts**:
  - Inside a component/body, declare `Mount("wrist").at(z: -0.3)`.
  - Attach another component/body with `.mountedAt(arm.wrist)` to adopt that mount's parent body and local transform (offsetting by any additional `.at(...)` / `.rotate(...)` on the child).
- **Mirroring** (`.mirrored(.x | .y | .z)`):
  - Position vectors negate the reflected axis component (`pos[a] = -pos[a]`).
  - `SlideJoint` axis vectors negate the reflected axis (`axis[a] = -axis[a]`).
  - `HingeJoint` axial vectors are pseudovectors, so the *other two* axes negate (`axis[b] = -axis[b], axis[c] = -axis[c]`), preserving physically mirrored pitching/rolling motion.
  - Child bodies, geoms, sites, mounts, and joints are transformed recursively.

---

## 7. Co-Location, Handles, Tags & Explicit Sections

### Co-located Modifiers
Attach these modifiers to a joint or site.
- Actuators: `.motor(gear:, ctrlRange:, ...)`, `.positionControl(kp:, ctrlRange:, ...)`, `.velocityControl(kv:, ctrlRange:, ...)`
- Joint/Actuator Sensors: `.encoder()`, `.posSensor()`, `.velSensor()`, `.actuatorForceSensor()`
- Site Sensors: `.touchSensor()`, `.imu()`, `.forceSensor()`, `.torqueSensor()`

### Typed Handles
```swift
let fl = Leg(side: 1).prefix("fl")
// fl.hip, fl.knee, fl.foot resolve to "fl_hip", "fl_knee", "fl_foot"
```

### Tags & Contact Expansion
Attach `.tag("foot")` or `.tag("agent_body")` to geoms or bodies. Reference them in `Contacts`:
```swift
Contacts {
    ExcludeContact(tag("torso"), tag("hip"))
    ContactPair(tag("foot"), tag("ground"), friction: [1.0, 0.005, 0.0001])
}
```
The compiler expands tag pairs into concrete MJCF `<exclude>` / `<pair>` elements (skipping self-pairs automatically).

### Explicit Top-Level Sections
Optional blocks inside `Model` when explicit ordering or global config is needed:
`Compiler`, `Option`, `Visual`, `Asset`, `World`, `Actuators`, `Sensors`, `Tendons`, `Equality`, `Contacts`.

---

## 8. Interoperability & Escape Hatches

1. **`ImportMJCF("path.xml", prefix: "gripper_")`**: Parses an existing MJCF XML file, prefixes declared names and rewrites internal cross-references (`joint`, `site`, `body1`, `body2`, `geom1`, `geom2`, `mesh`, `material`, `texture`, `tendon`), resolves relative mesh/texture paths, and merges `<asset>`, `<worldbody>`, `<actuator>`, `<sensor>`, `<tendon>`, `<contact>`, and `<equality>` into the current model. Can be placed inside a `Body` (and combined with `.mountedAt(...)` / `.at(...)`) or directly in `World`.
2. **`ImportURDF("path.urdf", prefix: "arm_")`**: Converts URDF link geometry and revolute, continuous, prismatic and fixed joints. The importer assigns link mass to the first geometry. Full inertia tensors, package URIs and transmissions are unsupported.
3. **`.raw(key: value, ...)`**: Passes arbitrary attributes straight through to the emitted MJCF XML element (e.g., `.raw(solref: [0.02, 1.0], solimp: [0.9, 0.95, 0.001])`).

---

## 9. Compiler Architecture

The compiler lives in `python/terek`. It uses the Python standard library. The optional MuJoCo dependency is loaded by the simulation and viewer APIs.

| Module | Responsibility |
|---|---|
| `syntax.py` | Tokenize source, parse expressions and blocks, and retain diagnostic locations |
| `values.py` | Check dimensions and type annotations, format SI values, and generate SplitMix64 streams |
| `runtime.py` | Resolve imports and evaluate control flow, functions and data files |
| `compiler.py` | Instantiate components and handles, build the model tree, and expand contact rules |
| `importers.py` | Read MJCF and URDF using ElementTree |
| `model.py` | Apply spatial transforms, validate names and references, and emit MJCF and the manifest |
| `cli.py` | Implement `build`, `check`, `inspect`, `watch`, `preview`, `export-lean` and `verify` |
| `viewer.py` | Run the MuJoCo viewer and reload changed models |

Each call to `terek.compile_file(path, params=None, *, verify=True)` or `terek.compile_str(source, name="<string>", base_dir=None, params=None, *, verify=True)` creates a fresh compiler. A failure raises `TerekCompileError` with printable `diagnostics` and an `errors` list.

### CompileResult

- `xml` contains deterministic, indented MJCF. Terek maps `.implicitFast` to the MJCF keyword `implicitfast`.
- `source_map` links named elements to their source file, line, column and prefix. Imported roots point to the import statement.
- `manifest` lists bodies, joints, actuators and sensors. Use `ctrl_index` to address `data.ctrl`. The `sensor_index` identifies a sensor. To locate its readings in `data.sensordata`, use `model.sensor_adr[index]` and `model.sensor_dim[index]`, or look up the sensor by name.
- `dependencies` lists source files and assets for live reload. In-memory source has no entry file.
- `warnings` contains nonfatal compiler diagnostics.

The `terek.load(path, params=None, *, verify=True)` helper returns a MuJoCo model. The `terek.load_with_manifest` variant returns the model and its full `CompileResult`.

## 10. Verification

A `Verify` block refers to previously instantiated handles in the current
scope. Place the quadruped check inside the torso after binding `fl`.

```swift
Verify {
    ForAll(limits(fl.hip.pitch), limits(fl.knee.pitch)) {
        assert(distance(fl.hip, fl.foot) >= 25.cm)
    }
}
```

The reference points are the hip body origin and the foot site center.
For a hip rotation and a knee rotation about local +Y, both at zero pivot
and reference, the supported chain has translations of lengths *a* and *b*
along local −Z. The Lean library proves the distance identity from the
rotations and translations. A common rigid frame, the hip rotation and a Y
reflection preserve distance. For knee angle *q* the squared distance is

$$d^2 = a^2 + b^2 + 2ab\cos(q).$$

At *a* = *b* = 1/4 m, the minimum on [−2π/3, 0] is exactly 1/4 m.
The continuous proof uses evenness and monotonicity of cosine. It does not
extend the claim to other legs, reachable directions, or dynamics.

The [slider example](examples/slider.terek) checks two spherical surfaces.
An alternative requirement on that model could be written as follows.

```swift
Verify {
    ForAll(limits(carriage.travel)) {
        assume(carriage.travel <= 50.mm)
        assert(clearance(carriage.tip, stop) >= 15.mm)
    }
    Exists(within(carriage.travel, 50.mm ... 60.mm)) {
        assert(noCollision(carriage.tip, stop))
        assert(clearance(carriage.tip, stop) <= 10.mm)
    }
}
```

### Language rules

- `ForAll` and `Exists` also accept the lowercase spellings `forall` and `exists`.
  Each universal assertion gives one result. An existential block requires
  one shared pose satisfying every assertion and produces one result.
- `limits(j)` binds a real coordinate over the declared closed interval.
  `within(j, lo ... hi)` restricts the domain and `atJoint(j, value)` fixes it.
  All three require a finite inclusive joint range. Repeated bindings, missing
  handles and unit errors are input errors. Use direct assertions for fixed geometry.
- Put assumptions before assertions in the quantifier. Each assumption compares
  a bound joint with an exact value. Multiple assumptions form a conjunction.
  A universal certificate also supplies a feasible point to avoid vacuous success.
- Compare `distance(a,b)` or `clearance(a,b)` with a length on the right using
  `>=`, `>`, `<=`, `<` or `==`. The available tactics are strongest for lower
  bounds. `noCollision(a,b)` means strictly positive clearance. A zero lower
  bound permits contact. Contact masks do not filter geometric claims.
- Verification expressions only read handles and values or perform arithmetic.
  They cannot draw random samples, call model functions or load data. Parameters
  resolve during the same expansion as the MJCF. Use decimal strings such as
  `"20.cm"` for exact Python overrides. A float without exact provenance
  cannot certify a bound. Degrees retain a rational coefficient of π.
- `Verify` creates no MJCF elements. `CompileResult.unchecked_claims` counts
  obligations at compilation time. This count is a snapshot and stays unchanged
  when a background check finishes.

### Post-compilation warnings

After a successful compilation with claims, the CLI and public Python API
schedule advisory verification using that exact model expansion. CLI builds
write the XML, source map and manifest first. Missing tools, unavailable
dependencies, `UNKNOWN` and `VIOLATED` produce noninteractive diagnostics.
The verifier cannot delay delivery of the model or change a successful build
exit code. Live sessions suppress results from superseded revisions.

Use `--no-verify` or the Python keyword `verify=False` to skip automatic
checks. Claim syntax, units and references are always validated. Only
`terek verify` and `terek.verify_file` wait for a proof verdict.

### Evidence and scope

`terek.export_lean(path, out_dir, params=None)` writes a pinned Lake project.
`Claims.lean` embeds the [robotics library](python/terek/lean/Robotics.lean)
and the generated declarations. `claims.json` records model handles, source
locations, exact values, parameters, assumptions and propositions. Only generated
identifiers and numeric expressions enter Lean. Exported goals are unchecked.
Unsupported goals carry a reason and produce no placeholder declaration.

`terek.verify_file(path, params=None, timeout=30, *, use_cache=True)` returns
a dictionary with `status`, `exit_code` and `claims`. Each run expands the
current model, generates its obligations and validates the Lean toolchain
and pinned dependencies in a fresh temporary project. The timeout covers
backend setup and checking.

The cache key includes the Terek version, verification target, permitted
axioms, Lean build, pinned Lake configuration and dependencies, shared Lean
library, and generated statement, proof and audit for one claim. Only
the generated declaration number is normalized. Each claim depends solely
on the shared library. Source locations and unrelated parameters can change
without affecting the proof. Unsupported geometry still yields `UNKNOWN`
before any cache lookup.

A cache hit sets `evidence.cached` to true. The evidence names the original
audited declaration and module digest, which can differ from the current
claim ID and full module digest after edits. Source locations, parameters
and any existential witness are regenerated. `VIOLATED` and `UNKNOWN` are
never reused. Cached runs trust the user's private temporary cache. Invalid
or unreadable entries cause a fresh check. For independent replay use
`terek verify --no-cache` or `use_cache=False` to skip both reads and writes.

Each accepted declaration has a second type ascription and a
transitive axiom audit. Only `propext`, `Classical.choice` and `Quot.sound`
are allowed. Counterexample search proposes a pose. Lean must prove its exact
coordinates, interval membership, assumptions and the negated assertion.
The witness is illustrative and carries no optimality claim.

The backend supports the two-hinge chain described above, spheres sharing
a frame, and spheres related by one coaxial X slide. The hinge solver uses
exact cosine bounds at 0°, 60°, 90°, 120° and 180°. Unsupported shapes,
unbound motion, off-axis sites, unsupported transforms, infeasible assumptions,
unsuccessful searches and budget exhaustion yield `UNKNOWN`. There is no
LeanCert, subdivision or general collision solver in this release.

The trusted translation includes Terek parsing, component expansion, exact
arithmetic propagation, frame recognition and statement generation. Lean
checks the resulting mathematics for **ideal source geometry** at the given
parameter values. The theorem assumes the declared joint domains. It does
not bound the error of rounded MJCF, physical tolerances or simulation steps.
