# Lean verification in Terek

Terek checks geometric claims about the ideal source model using Lean 4 and
Mathlib. The [language specification](SPEC.md#10-verification) describes
the supported geometry and the limits of each guarantee. This guide covers
setup, examples and design goals for extending the backend.

## Setup

Install Terek, Git and Elan. Run the following commands from the repository
root to export a replayable Lake project and prepare the pinned toolchain.

```sh
terek export-lean examples/quadruped.terek --out .terek-lean
(
  cd .terek-lean
  elan toolchain install "$(cat lean-toolchain)"
  lake exe cache get Mathlib.Analysis.SpecialFunctions.Trigonometric.Basic Mathlib.Tactic.Linarith Mathlib.Tactic.NormNum Mathlib.Tactic.Ring
  lake env lean Claims.lean
)
terek verify examples/quadruped.terek --no-cache
```

Export uses only Python. Set `TEREK_LEAN_PROJECT` to reuse a prepared Lake
project elsewhere. The verifier checks the locked dependency revisions and
Lean version before reusing evidence. Run `TEREK_TEST_LEAN=1 python -m unittest discover -s python/tests -v` to include the proof integration tests.

The verifier uses the same expansion as the compiler. In a live session,
new edits supersede old checks. A one-shot build sends warnings to stderr
after compilation. When stderr is captured, the command prints the path
to a temporary result log so callers can finish reading immediately.
For scripts that need a verdict before exiting, use `terek verify` or
`terek.verify_file(path)`.

## 1. Clearance on a slider

Consider two spheres on the same axis. One is fixed at 100 mm and the other moves toward it. Their radii are 20 mm and 15 mm. The design requires 5 mm of surface clearance.

```swift
Model("slider") {
    World {
        let stop = Sphere(radius: 20.mm).name("stop").at(x: 100.mm)
        let carriage = Body("carriage") {
            SlideJoint("travel", axis: .x).range(0.mm ... 60.mm)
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

With travel limited to 60 mm the minimum gap is exactly 5 mm. Extend the limit to 65 mm and 62 mm becomes a valid counterexample, with 3 mm remaining. The spheres still do not overlap. A collision-only check would miss the violation.

A proposed diagnostic for the second case follows.

```text
VIOLATED  slider.terek   clearance(carriage.tip, stop) >= 5.mm
  Domain     carriage.travel in [0, 65] mm
  Witness    carriage.travel = 62 mm
  Gap        3 mm, short by 2 mm
  Scope      ideal source geometry
```

Show the source line, component instance and joint values. Offer a machine-readable witness for the viewer. A witness need only demonstrate failure. Call it the worst case only if a separate optimization proof establishes that fact.

### Why this is the first milestone

This exercises handles, units, joint bounds, geometry, code generation, proof checking and diagnostics without requiring trigonometry. It also gives the project a regression test for an exact boundary, a violated property and an unsupported case.

## 2. The quadruped acceptance test

The [quadruped](examples/quadruped.terek) declares this block inside `Body("torso")`, after the `fl` binding. That keeps the component handle in scope. Both the hip and knee name their joint `pitch`, so resolve the full paths.

```swift
Verify {
    ForAll(limits(fl.hip.pitch), limits(fl.knee.pitch)) {
        assert(distance(fl.hip, fl.foot) >= 25.cm)
    }
}
```

Here `fl.hip` denotes the body origin and `fl.foot` the site center. The foot sphere's surface is a different target. The torso's free pose and the hip rotation apply a common rigid motion to both points. Prove that distance is invariant under this motion before removing those variables from the calculation.

Both links have length $a = b = 1/4$ m by default. For a knee angle $q$ in `[-120°, 0°]`, the squared distance in square meters is

$$
d^2 = a^2+b^2+2ab\cos q = \frac{1+\cos q}{8}.
$$

Cosine is even and decreases on `[0, π]`. Thus `cos q ≥ −1/2` and `d² ≥ 1/16 m²`. Since distance is nonnegative, the foot stays at least 25 cm from the hip. Equality occurs at −120°. A 30 cm requirement fails there, for example with hip pitch 0°.

Prove the two-link identity once from the actual frame transforms in Lean. Instantiate it only after checking the hinge axes, pivots, reference angles and offsets. A changed site offset must alter the goal or make that lemma inapplicable. Matching names such as “knee” must never select a geometric formula by itself.

| Change to the model or claim | Expected outcome |
| --- | --- |
| Default leg, minimum 25 cm | VERIFIED, including the endpoint |
| Default leg, minimum 30 cm | VIOLATED at −120° |
| Both links changed to 20 cm, minimum 25 cm | VIOLATED at −120° with distance 20 cm |
| Mirrored right leg, original dimensions | Same distance after proving the reflection preserves the relevant geometry |
| Foot site moved off the link axis | Prove the new expression or return UNKNOWN |

This is a bound on radial distance. It says nothing about reaching every point in the surrounding spherical shell, motor torque, stability, or the absence of collisions elsewhere.

## 3. Language contract

Use capitalized blocks to fit the current node grammar. Lowercase calls inside them describe expressions. Existing code without verification blocks should retain its behavior.

| Construct | Meaning |
| --- | --- |
| `Verify { ... }` | Capture claims in lexical scope. Emit no MJCF nodes. |
| `ForAll(limits(j), ...)` | Quantify over the Cartesian product of the declared, closed joint intervals. |
| `ForAll(within(j, lo ... hi))` | Quantify over a narrower interval contained in the declared limits. |
| `atJoint(j, value)` | Fix one coordinate within its domain. Use alongside other domain arguments. |
| `assert(predicate)` | Create a named, source-located proof obligation. |
| `distance(a, b)` | Euclidean distance between two defined reference points. |
| `clearance(a, b)` | Signed surface gap for a supported geometry pair. Positive means separated. |
| `noCollision(a, b)` | Require strictly positive clearance. Use `>= 0.mm` explicitly when touching is allowed. |
| `Exists(...)` | Find one pose satisfying all assertions in the block. |
| `assume(predicate)` | Restrict a domain. Universal proofs require a feasible pose. |

**Rules for geometric claims**

- Evaluate declarations for one concrete expansion of the model, including parameter overrides and the seed. A proof for that expansion does not cover every possible design or seed.
- Accept explicit, finite, inclusive ranges with the right physical dimension. Reject inverted intervals, duplicate joint bindings, unresolved handles and out-of-limit requests. Allow a fixed pose. Reject half-open ranges until their endpoint semantics are implemented.
- Every joint affecting the predicate must be quantified, fixed, or eliminated by a justified invariance argument. Never silently set a missing coordinate to zero. A free base can cancel for relative distances while remaining essential for distance to the floor.
- Keep requirements separate from assumptions. Joint limits define the domain of a kinematic claim. They do not establish that a simulated or physical joint remains inside it over time.
- Use explicit geometry handles first. Check geometric separation even for pairs suppressed by `ExcludeContact`, masks or MuJoCo's normal contact filtering. Later group queries should record every expanded pair and reject empty selections.
- Keep verification expressions pure. Do not advance the random stream, load new assets, allocate model names or change component ordering while collecting a claim.

Each universal assertion gets its own result. An existential block with several assertions must use **one shared witness** for their conjunction. Failure to find that witness leaves the claim unresolved.

## 4. Compiler integration

The current [compiler](python/terek/compiler.py) constructs a [model tree](python/terek/model.py), expands contacts, validates the model and emits XML. The verification path works alongside emission. The public `CompileResult` remains usable without Lean.

| Module | Verification responsibility |
| --- | --- |
| [syntax.py](python/terek/syntax.py) | Reuse `Call`, `Expr`, `Stmt` and token positions. Preserve the original text of numeric literals. Validate the restricted block grammar. |
| [runtime.py](python/terek/runtime.py) | Resolve declaration bindings while the lexical environment exists. Retain provenance for numeric parameters and overrides that affect a claim. |
| [compiler.py](python/terek/compiler.py) | Intercept `Verify` before ordinary execution of its body. Store symbolic expressions and stable references to instantiated elements. Resolve final geometry after attachment, mirroring and validation. |
| [values.py](python/terek/values.py) | Keep ordinary evaluation fast. Add an exact representation for the supported subset. A continuous domain must never use the integer iterator in `Interval.__iter__`. |
| [model.py](python/terek/model.py) | Share the finalized topology, transform order, joint identities and size conventions with verification. Track exact transform data through the same operations. |
| [cli.py](python/terek/cli.py) and [public API](python/terek/__init__.py) | Add explicit export and verification entry points with lazy backend loading. Preserve existing commands and return types. |

### Representation and precision

Build a small typed representation of each claim and the model elements it depends on. Keep a link back to the original source token and instantiated path for every reference.

- **Frame** holds a stable identifier, parent, local pose and ordered joints.
- **Joint** holds its kind, axis, pivot, reference coordinate, unit and domain.
- **Geometry or point** holds its frame, local transform and shape parameters.
- **Claim** holds the quantifier, coordinate bindings, assumptions, predicate, model identity and source span.

Use exact fractions for decimal literals and rational unit conversions. Preserve degree literals as rational multiples of π. For example, `25.cm` becomes `1/4` m and `-120.deg` becomes `-2π/3`. Recovering exact input from a rounded float is unreliable. Carry exact expressions from tokens through arithmetic, component arguments and modifiers, or mark the affected claim unsupported.

Terek currently formats floating-point XML values to six decimal places. The quadruped's knee endpoint becomes `-2.094395` rad. Label the initial proof target **ideal source geometry**. A distinct future target could check the exported decimal model or enclose conversion errors with certified bounds. Neither target automatically proves behavior under a physics integrator or manufacturing tolerances.

Resolve geometry conventions once. Terek's box dimensions become half-extents in MJCF, and capsule length becomes a half-length in the shape data. Preserve the different mirror rules for hinge axes and translation vectors. Unsupported imports, geometry-changing defaults, raw overrides or transforms affecting a claim must produce UNKNOWN with the originating location. Unrelated visual settings should not block a proof.

## 5. Using Lean directly

Place reusable definitions and lemmas in a small Lean project with a pinned toolchain and dependency lock. Emit one generated module per model with a separate declaration per claim. Use an allowlisted expression emitter and generated identifiers. Keep user strings in a source map and never splice arbitrary model text into executable Lean.

1. Encode the relevant robot data and the original predicate using Lean definitions for frames, distances and shapes.
2. Apply proved lemmas to reduce geometry to algebra. Lean must check each reduction, including any simplification suggested by Python.
3. Try exact tactics first. Use Mathlib for real arithmetic, cosine monotonicity and identities. Evaluate LeanCert's kernel mode for bounded transcendental expressions that remain.
4. Check the expected declaration and proposition, compiler status and transitive axiom dependencies. Reject missing declarations, placeholders, arbitrary axioms and native evaluation in strict mode. Allow only the standard foundations `propext`, `Classical.choice` and `Quot.sound`.
5. For a failed universal requirement, search for a candidate pose. Verify membership in the original domain and the strict negation of the assertion in Lean before reporting VIOLATED.

### Reproducible arithmetic example

The following standalone Lean 4.36 example uses millimeters and exact rational coordinates. It checks the scalar inequality and a candidate witness. The production backend must additionally justify the geometric reduction and cover all real coordinates for a continuous claim.

```lean
import Std

def clearance (q : Rat) : Rat := 100 - q - 15 - 20

theorem safe_travel (q : Rat) (_lo : 0 ≤ q) (hi : q ≤ 60) :
    5 ≤ clearance q := by
  unfold clearance
  grind

theorem too_far : ∃ q : Rat, 0 ≤ q ∧ q ≤ 65 ∧ clearance q < 5 := by
  refine ⟨62, ?_⟩
  unfold clearance
  grind

#print axioms safe_travel
#print axioms too_far
```

For the slider, sphere-center distance is `|100 − q|` mm. The domain implies `100 − q ≥ 0`, so subtracting the radii yields the expression above. General sphere separation with nonnegative margin `m` can use a squared-distance lemma.

$$
\|c_1-c_2\|^2 \ge (r_1+r_2+m)^2
\quad\Longrightarrow\quad
\operatorname{clearance}(S_1,S_2)\ge m.
$$

For capsules, a later proof can bound the distance between every pair of points on the centerline segments. Conservative enclosing volumes can certify separation. Overlapping enclosures alone give no evidence that the original shapes intersect.

### What remains trusted

Lean checks the proposition it receives. The translation from Terek into that proposition is part of the trusted implementation. Include the normalized model, units, assumptions, resolved pairs and generated statement in inspectable output. Compare forward kinematics against MuJoCo at boundary and interior poses to detect translation bugs. These comparisons are regression tests and cannot establish universal claims.

An external optimizer or a sampling routine may suggest witnesses or subdivisions. For a subdivided proof, check that the subdomains cover the original domain, including every boundary, and that the property holds on each. Budget exhaustion yields UNKNOWN. Never promote a sampling result to VERIFIED.

## 6. Commands, results and distribution

```sh
terek check robot.terek
terek export-lean robot.terek --out build/proof
terek verify robot.terek --timeout 30 --json
terek verify robot.terek --param thighLen=20.cm --param shinLen=20.cm
```

The base package remains dependency-free. Ordinary commands validate claim syntax and references. After compilation, check claims in the background when Lean is available and warn if setup is missing or a claim fails. The build succeeds independently of proof results. Users can skip advisory checks with `--no-verify` or `verify=False`. Export generates a replayable project using packaged templates without invoking Lean. Verification runs the pinned project through Lake in an isolated working directory with a bounded runtime. Document explicit setup and offline reuse. Avoid automatic installation during model compilation.

Python entry points are `terek.export_lean(path, out_dir, params=None)` and `terek.verify_file(path, params=None, timeout=30, *, use_cache=True)`. The latter returns a report with one record per assertion. Each record includes the claim ID, source location, instance, domain, target, status, evidence and reason. Keep exact witness values separate from rounded display values.

| Outcome | Evidence | Suggested process exit |
| --- | --- | --- |
| VERIFIED | All requested claims have accepted proofs | 0 |
| VIOLATED | At least one checked counterexample | 1 |
| UNKNOWN | Incomplete proof, unsupported geometry or time budget exhausted | 3 |
| Command error | Invalid input, missing backend, failed invocation or no claims selected | 2 |

Preserve every individual result. For mixed results, report an infrastructure error first, then a violation, then unresolved claims. An explicit verification job must never succeed with zero checked claims.

Cache successful audited evidence per generated theorem and proof, including the shared Lean context, translation version, toolchain, library revisions and trust policy. Resolve dependencies, parameters and seeds before looking up proofs. Reuse a proof when unrelated edits leave its mathematical inputs unchanged. Use `--no-cache` for fresh replay. Retain enough information to replay proofs independently. Live preview may run verification in the background and must label pending or stale results.

## 7. Delivery plan and tests

| Milestone | Deliverable | Exit condition |
| --- | --- | --- |
| 1. Language and collection | Parse scoped claims and export normalized slider data | Existing examples retain XML, manifests and ordering. Invalid bindings and units produce source diagnostics. |
| 2. Real slider proof | Generate a Lean module from the actual two spheres and slide joint | Prove the 60 mm case over the reals, validate the 62 mm witness for the extended range, and handle timeout without success. |
| 3. Hinges and frames | Prove the two-link identity, rigid-motion invariance and angular bound | Pass the quadruped cases above, including changed lengths, site offsets and a mirrored leg. |
| 4. Collision coverage | Add more primitive pairs, explicit pair groups and certified subdivision | Prove separated examples, expose narrow collisions missed by coarse sampling and return UNKNOWN for unresolved boxes. |
| 5. Broader design questions | Add assumptions, shared existential witnesses and bounded design parameters | Reject vacuous success and distinguish one concrete build from an entire family of robots. |

Run ordinary Python tests without Lean. Add a separate pinned CI job that actually replays the Lean modules. Include negative tests for a proof of the wrong statement, an injected `sorry`, a stale result after a parameter change, a disabled contact pair, an unbound coordinate and a failed Lean process. Keep [MuJoCo loading and simulation tests](python/tests/test_mujoco.py) as an independent check.

**Recommended starting point.** Implement the slider through the complete path before generalizing the solver. The first meaningful demo is one model edit that turns an accepted continuous proof into a checked counterexample, with no manual Lean code required from the robot designer.

## References

- [Terek specification](SPEC.md) covers existing syntax, units, handles and model construction.
- [Lean proof validation](https://lean-lang.org/doc/reference/latest/ValidatingProofs/) explains declaration and axiom checks.
- [Mathlib trigonometric lemmas](https://leanprover-community.github.io/mathlib4_docs/Mathlib/Analysis/SpecialFunctions/Trigonometric/Basic.html) include cosine monotonicity on the required interval.
- [LeanCert](https://github.com/alerad/leancert) documents checked interval bounds and the difference between native and kernel checking. Evaluate compatibility with the pinned Lean release before adding it.
- [MuJoCo computation](https://mujoco.readthedocs.io/en/stable/computation/index.html) describes contact generation and filtering. [MuJoCo modeling](https://mujoco.readthedocs.io/en/stable/modeling.html) explains soft constraints.
