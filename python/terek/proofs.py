"""Plan certificates with rational arithmetic. Only Lean can accept a plan."""
from __future__ import annotations

import itertools
import math
import operator
from dataclasses import dataclass
from fractions import Fraction as F

from .geometry import COSINES, Unsupported, exact

REL = {"<": "<", "<=": "≤", ">": ">", ">=": "≥", "==": "="}
NEG = {"<": ">=", "<=": ">", ">": "<=", ">=": "<", "==": "!="}
CMP = {"<": operator.lt, "<=": operator.le, ">": operator.gt,
       ">=": operator.ge, "==": operator.eq}
ANGLES = {
    F(0): ("0", "Real.cos_zero"), F(1, 3): ("π / 3", "Real.cos_pi_div_three"),
    F(1, 2): ("π / 2", "Real.cos_pi_div_two"), F(2, 3): ("2 * π / 3", "Terek.cos120"),
    F(1): ("π", "Real.cos_pi"),
}


def real(r, angle=False):
    """Only fractions can enter generated Lean numeric expressions."""
    r = F(r)
    pi = " * π" if angle and r else ""
    return f"({r.numerator}{pi} / {r.denominator} : ℝ)"


def measure(metric, values):
    numbers = list(map(real, metric.constants))
    if metric.kind == "leg":
        args = [str(metric.flip).lower(), *numbers, *(values[n] for n in metric.variables)]
        return "legDistance f " + " ".join(args)
    if metric.kind == "slide":
        numbers.insert(3, values[metric.variables[0]])
        return "slideGap f " + " ".join(numbers)
    x, y, z, u, v, w, r, s = numbers
    return f"sphereGap (f.move ⟨{x}, {y}, {z}⟩) (f.move ⟨{u}, {v}, {w}⟩) {r} {s}"


def holds(metric, op, margin, pose):
    data = metric.square_and_radii(pose)
    if data is None:
        return None
    sq, radius = data
    threshold = margin + radius
    if threshold < 0:
        return CMP[op](0, threshold)
    return CMP[op](sq, threshold**2)


def witness_data(metrics, domains, pose):
    coords = {}
    for name, (low, high, angle) in domains.items():
        value = pose[name]
        coords[name] = {"exact": str(value), "unit": "pi rad" if angle else "m",
                        "display": f"{float(value * 180):g}°" if angle else f"{float(value * 1000):g} mm"}
    measurements = []
    for metric, _, margin in metrics:
        squared, radii = metric.square_and_radii(pose)
        root = F(math.isqrt(squared.numerator), math.isqrt(squared.denominator))
        measured = root - radii if root**2 == squared else None
        measurements.append({
            "squared_center_distance_m2": str(squared), "radii_m": str(radii),
            "value_m": str(measured) if measured is not None else None,
            "display": f"{(math.sqrt(float(squared))-float(radii))*1000:g} mm",
            "required_m": str(margin),
        })
    return {"coordinates": coords, "measurements": measurements}


@dataclass
class Plan:
    name: str
    statement: str
    proof: str
    outcome: str
    witness: dict | None = None

    def source(self):
        # Independent type ascription ties the checked declaration to the expected proposition.
        return (f"theorem {self.name} : {self.statement} := by\n{indent(self.proof)}\n"
                f"theorem audit_{self.name} : {self.statement} := {self.name}\n"
                f"#print axioms audit_{self.name}\n")


def indent(s):
    return "\n".join("  " + line for line in s.splitlines())


def propose(domains, assumptions, metrics):
    """Candidate coordinates only. Continuous domains are never discretized for proofs."""
    candidates = {}
    narrowed = {}
    for name, (low, high, angle) in domains.items():
        for joint, op, bound in assumptions:
            if joint == name:
                if op in (">", ">=", "=="):
                    low = max(low, bound)
                if op in ("<", "<=", "=="):
                    high = min(high, bound)
        if low > high:
            raise Unsupported("infeasible assumptions")
        narrowed[name] = (low, high)
        values = [F(0)]
        # Include an interior violating pose for a slide passing a clearance boundary.
        for m, _, margin in metrics:
            if m.kind == "slide" and m.variables[0] == name:
                x, y, sign, r, s = m.constants
                contact = (y - x) / sign
                threshold = contact - (r + s + margin)
                if low <= threshold < high:
                    values.append(F(math.floor(500 * (threshold + high)), 1000))
                values.append(contact)
        values.extend([low, high, (low + high)/2])
        if angle:
            values.extend(sign * v for v in COSINES for sign in (-1, 1))
        candidates[name] = [v for v in dict.fromkeys(values) if low <= v <= high and all(
            CMP[op](v, b) for j, op, b in assumptions if j == name)]
        if not candidates[name]:
            raise Unsupported("no feasible pose for assumptions")
    poses = (dict(zip(candidates, coords)) for coords in
             itertools.islice(itertools.product(*candidates.values()), 256))
    return narrowed, poses


def constraints(domains, assumptions, values):
    conditions = []
    for name, (lo, hi, angle) in domains.items():
        v = values[name]
        conditions += [f"{real(lo, angle)} ≤ {v}", f"{v} ≤ {real(hi, angle)}"]
    for name, op, bound in assumptions:
        conditions.append(f"{values[name]} {REL[op]} {real(bound, domains[name][2])}")
    return conditions


def predicate(metric, op, bound, values):
    m = measure(metric, values)
    if op in (">=", ">"):
        return f"{real(bound)} {'≤' if op == '>=' else '<'} {m}"
    return f"{m} {REL.get(op, '≠')} {real(bound)}"


def close_numeric(op):
    if op == "<":
        return "apply (Real.sqrt_lt (by norm_num) (by norm_num)).mpr\nnorm_num"
    if op == "<=":
        return "apply (Real.sqrt_le_left (by norm_num)).mpr\nnorm_num"
    if op == ">=":
        return "apply Real.le_sqrt_of_sq_le\nnorm_num"
    if op == ">":
        return "apply (Real.lt_sqrt (by norm_num)).mpr\nnorm_num"
    return "norm_num"


def metric_proof(metric, op, margin, narrowed, pose=None):
    if metric.kind == "slide":
        x, y, direction, _, _ = metric.constants
        name = metric.variables[0]
        lo, hi = narrowed[name] if pose is None else (pose[name], pose[name])
        ends = [x + direction*q - y for q in (lo, hi)]
        if max(ends) <= 0:
            rule = "abs_of_nonpos"
        elif min(ends) >= 0:
            rule = "abs_of_nonneg"
        else:
            raise Unsupported("slide crosses the second center; subdivision required")
        return f"rw [slide_gap, {rule} (by linarith)]\nlinarith"
    if metric.kind == "static":
        # Algebraic squared-distance bounds for fixed spheres, including tangency.
        *_, r, s = metric.constants
        threshold = margin + r + s
        if threshold < 0:
            raise Unsupported("negative center-distance threshold")
        return static_proof(metric, op, threshold)
    knee = metric.variables[1]
    if pose is not None:
        k = pose[knee]
        expr, lemma = ANGLES[abs(k)]
        arg = f"-({expr})" if k < 0 else f"({expr})"
        rewrite = f"show {real(k, True)} = {arg} by ring, "
        if k < 0:
            rewrite += "Real.cos_neg, "
        return f"rw [two_link, {rewrite}{lemma}]\n" + close_numeric(op)
    if op not in (">=", ">"):
        raise Unsupported("only radial lower bounds supported for continuous legs")
    max_angle = max(map(abs, narrowed[knee]))
    t = next((v for v in ANGLES if v >= max_angle), None)
    if t is None:
        raise Unsupported("knee range outside [-π, π]")
    expr, lemma = ANGLES[t]
    a, b = metric.constants
    if not CMP[op](a*a + b*b + 2*a*b*COSINES[t], margin**2):
        raise Unsupported("no exact cosine bound or validated counterexample available")
    tactic = "reach" if op == ">=" else "strict_reach"
    return ("rw [two_link]\n"
            f"apply {tactic} _ _ _ ({real(COSINES[t])}) _ (by norm_num) (by norm_num) _ (by norm_num)\n"
            f"have hc : Real.cos ({expr}) = {real(COSINES[t])} := by rw [{lemma}]; norm_num\n"
            "rw [← hc]\napply Terek.cos_bound <;> linarith [Real.pi_pos]")


def static_proof(metric, op, threshold):
    squared, _ = metric.square_and_radii({})
    sign = {">": "<", ">=": "≤", "<=": "≥", "<": ">", "==": "=", "!=": "≠"}[op]
    return ("unfold sphereGap\nrw [rigid_distance]\nunfold distance\nsimp only [sqDist]\n"
            f"have h : {real(threshold)} {sign} Real.sqrt {real(squared)} := by\n"
            + indent(close_numeric(op)) + "\nnorm_num at h ⊢ <;> linarith")


def concrete(domains, assumptions, metrics, pose, narrowed, violated):
    # Prove membership and the predicate at the very same exact coordinates.
    values = {n: real(v, domains[n][2]) for n, v in pose.items()}
    variables = {n: f"q{i}" for i, n in enumerate(domains)}
    facts = constraints(domains, assumptions, variables)
    steps = ["linarith [Real.pi_pos]"] * len(facts)
    for m, op, bound in metrics:
        relation = NEG[op] if violated else op
        facts.append(predicate(m, relation, bound, variables))
        steps.append(metric_proof(m, relation, bound, narrowed, pose))
    # Bind the exact pose outside the common frame and share it across all goals.
    prefix = ""
    proof = ""
    if variables:
        prefix = "∃ " + " ".join(variables.values()) + " : ℝ, "
        prefix += " ∧ ".join(f"{v} = {values[n]}" for n, v in variables.items()) + " ∧ "
        proof = "refine ⟨" + ", ".join([*values.values(), *(["rfl"] * len(values)), "?_"]) + "⟩\n"
    proof += "intro f\n"
    if len(facts) > 1:
        proof += "refine ⟨" + ", ".join(["?_"] * len(facts)) + "⟩\n"
        proof += "\n".join("· " + step.replace("\n", "\n  ") for step in steps)
    else:
        proof += steps[0]
    return prefix + "∀ f : Rigid, " + " ∧ ".join(facts), proof


def plan_claim(geometry, claim, record):
    domains = {}
    for d in claim.domains:
        geometry.check(d.joint.element)
        lo, hi = exact(d.low, d.angle), exact(d.high, d.angle)
        a, b = [exact(x, d.angle) for x in d.joint.element.attrs["range"]]
        if not a <= lo <= hi <= b or a >= b:
            raise d.token.error("invalid exact joint interval")
        domains[d.joint.name] = (lo, hi, d.angle)
    assumptions = [(n, op, exact(v, domains[n][2])) for n, op, v in claim.assumptions]
    metrics = [(geometry.metric(p, set(domains)), p.op, exact(p.bound)) for p in claim.predicates]
    record["reductions"] = [dict(kind=m.kind, constants=list(map(str, m.constants)),
                                 variables=m.variables, reflected_y=m.flip) for m, _, _ in metrics]
    narrowed, poses = propose(domains, assumptions, metrics)
    existential = claim.quantifier == "exists"
    feasible = None
    for pose in poses:
        if feasible is None:
            feasible = pose
        results = [holds(m, op, bound, pose) for m, op, bound in metrics]
        if (existential and all(results)) or (not existential and results[0] is False):
            statement, proof = concrete(domains, assumptions, metrics, pose, narrowed, not existential)
            return Plan(record["id"], statement, proof, "VERIFIED" if existential else "VIOLATED",
                        witness_data(metrics, domains, pose))
    if existential:
        raise Unsupported("no shared satisfying witness found")
    if feasible is None:
        raise Unsupported("no feasible pose")
    m, op, bound = metrics[0]
    vars_ = {n: f"q{i}" for i, n in enumerate(domains)}
    facts = constraints(domains, assumptions, vars_)
    variables = "".join(f" ({v} : ℝ)" for v in vars_.values())
    goal = f"∀ (f : Rigid){variables}, " + " → ".join([*facts, predicate(m, op, bound, vars_)])
    names = ["f", *vars_.values(), *(f"_h{i}" for i in range(len(facts)))]
    proof = "intro " + " ".join(names) + "\n" + metric_proof(m, op, bound, narrowed)
    if facts:
        vals = {n: real(v, domains[n][2]) for n, v in feasible.items()}
        feasible_facts = constraints(domains, assumptions, vals)
        goal = "(" + " ∧ ".join(feasible_facts) + ") ∧ (" + goal + ")"
        proof = "constructor\n· exact ⟨" + ", ".join(["by linarith [Real.pi_pos]"] * len(facts)) + "⟩\n· " + proof.replace("\n", "\n  ")
    return Plan(record["id"], goal, proof, "VERIFIED")
