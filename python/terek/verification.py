"""Optional verification backend. Export needs only Python. Checking uses pinned Lake."""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
import time
from dataclasses import replace
from pathlib import Path

from . import __version__, proof_cache
from .compiler import Compiler
from .geometry import Geometry, Unsupported, describe, location
from .proofs import plan_claim
from .syntax import TerekCompileError

TEMPLATES = Path(__file__).with_name("lean")
PROJECT_FILES = ("lean-toolchain", "lakefile.toml", "lake-manifest.json")
ALLOWED = {"propext", "Classical.choice", "Quot.sound"}
TARGET = "ideal source geometry"


def prepare(path, params):
    compiler = Compiler(params)
    compiler.compile(path)
    return prepare_compiled(compiler)


def prepare_compiled(compiler):
    """Use the exact expansion that produced the emitted XML, even if files change."""
    if not compiler.claims:
        raise TerekCompileError("no assertions selected; add a Verify block")
    geometry = Geometry(compiler.model)
    report = {
        "model": compiler.model.name, "target": TARGET,
        "toolchain": (TEMPLATES / "lean-toolchain").read_text().strip(),
        "mathlib": json.loads((TEMPLATES / "lake-manifest.json").read_text())["packages"][0]["rev"],
        "parameters": {name: dict(value=describe(v), source=location(t), overridden=overridden)
                       for name, (v, t, overridden) in compiler.parameters.items()},
        "dependencies": list(compiler.dependencies),
        "claims": [],
    }
    plans = []
    for i, claim in enumerate(compiler.claims, 1):
        p = claim.predicates[0]
        record = {
            "id": f"claim_{i}", "quantifier": claim.quantifier, "target": TARGET,
            "source": location(p.token), "instance": claim.scope or p.left.name,
            "domain": [{"joint": d.joint.name, "low": describe(d.low), "high": describe(d.high),
                        "unit": "rad" if d.angle else "m", "source": location(d.token)}
                       for d in claim.domains],
            "assumptions": [[name, op, describe(value)] for name, op, value in claim.assumptions],
            "predicates": [dict(kind=x.kind, left=x.left.name, right=x.right.name, op=x.op,
                                bound_m=describe(x.bound), text=x.token.source_line.strip(),
                                source=location(x.token)) for x in claim.predicates],
            "geometry": geometry.normalized(claim),
            "status": "UNKNOWN", "reason": "export only; proof not checked", "evidence": None,
        }
        report["claims"].append(record)
        try:
            plan = plan_claim(geometry, claim, record)
        except Unsupported as error:
            record["reason"] = str(error)
            continue
        plans.append(plan)
        record["statement"] = plan.statement
        record["goal"] = "counterexample" if plan.outcome == "VIOLATED" else "requirement"
    return report, plans


def module(plans):
    library = (TEMPLATES / "Robotics.lean").read_text(encoding="utf-8")
    return library + "\nopen Terek Real\n\n" + "\n".join(p.source() for p in plans)


def project(folder, plans):
    folder.mkdir(parents=True, exist_ok=True)
    for name in PROJECT_FILES:
        shutil.copyfile(TEMPLATES / name, folder / name)
    source = module(plans)
    (folder / "Claims.lean").write_text(source, encoding="utf-8")
    return hashlib.sha256(source.encode()).hexdigest()


def export_lean(path, out_dir, params=None):
    """Emit an independently replayable module and source map without invoking Lean."""
    report, plans = prepare(path, params)
    folder = Path(out_dir)
    report["module_sha256"] = project(folder, plans)
    (folder / "claims.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n",
                                        encoding="utf-8")
    return report


class BackendError(Exception):
    pass


def packages(path):
    configured = os.getenv("TEREK_LEAN_PROJECT")
    roots = [Path(configured)] if configured else [
        Path.cwd() / ".terek-lean", Path(path).resolve().parent / ".terek-lean",
        Path(path).resolve().parent.parent / ".terek-lean",
    ]
    for root in roots:
        directory = root / ".lake/packages"
        if directory.is_dir():
            return directory.resolve()
    raise BackendError("missing Mathlib build; prepare .terek-lean or set TEREK_LEAN_PROJECT")


def run(command, cwd, deadline, env):
    left = deadline - time.monotonic()
    if left <= 0:
        raise TimeoutError
    try:
        return subprocess.run(command, cwd=cwd, env=env, timeout=left,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, encoding="utf-8", errors="replace")
    except subprocess.TimeoutExpired as exc:
        raise TimeoutError from exc


def backend(path, folder, deadline):
    directory = packages(path)
    env = os.environ.copy()
    for key in ("LEAN_PATH", "LEAN_SRC_PATH", "LEAN_SYSROOT", "ELAN_TOOLCHAIN", "LAKE_HOME"):
        env.pop(key, None)
    pin = (folder / "lean-toolchain").read_text().strip()
    if not shutil.which("lake"):
        raise BackendError("Lake is unavailable")
    if shutil.which("elan"):
        installed = run(["elan", "toolchain", "list"], folder, deadline, env)
        if installed.returncode or pin not in installed.stdout.split():
            raise BackendError(f"install the pinned toolchain with elan toolchain install {pin}")
    lock = json.loads((folder / "lake-manifest.json").read_text())
    for package in lock["packages"]:
        root = directory / package["name"]
        if not root.is_dir():
            raise BackendError(f"missing Lake dependency {package['name']}")
        revision = run(["git", "rev-parse", "HEAD"], root, deadline, env)
        if revision.returncode or revision.stdout.strip() != package["rev"]:
            raise BackendError(f"revision mismatch for {package['name']}")
    if not (directory / "mathlib/.lake/build/lib/lean/Mathlib/Analysis/SpecialFunctions/"
                        "Trigonometric/Basic.olean").is_file():
        raise BackendError("Mathlib cache missing; run lake exe cache get in the pinned project")
    (folder / ".lake").mkdir()
    (folder / ".lake/packages").symlink_to(directory, target_is_directory=True)
    version = run(["lean", "--version"], folder, deadline, env)
    if version.returncode or "version 4.36.0," not in version.stdout:
        raise BackendError("expected Lean 4.36.0")
    return env, version.stdout.strip()


def audit(output, name):
    # A successful exit alone also accepts files containing placeholders.
    if re.search(r"\b(sorry|sorryAx|admit|native_decide)\b", output):
        raise BackendError("untrusted proof or placeholder")
    matches = re.findall(rf"^'audit_{name}' depends on axioms: \[([^\]]*)\]$", output, re.M)
    if len(matches) != 1:
        raise BackendError(f"missing axiom audit for {name}")
    axioms = {item.strip() for item in matches[0].split(",") if item.strip()}
    if not axioms <= ALLOWED:
        raise BackendError(f"forbidden axioms for {name}: {sorted(axioms - ALLOWED)}")
    return sorted(axioms)


def summary(report):
    statuses = [r["status"] for r in report["claims"]]
    if report.get("error"):
        report.update(status="UNKNOWN", exit_code=2)
    elif "VIOLATED" in statuses:
        report.update(status="VIOLATED", exit_code=1)
    elif not statuses or "UNKNOWN" in statuses:
        report.update(status="UNKNOWN", exit_code=3)
    else:
        report.update(status="VERIFIED", exit_code=0)
    return report


def accept(record, plan, evidence):
    record.update(status=plan.outcome, reason=None, evidence=evidence)
    if plan.witness is not None:
        record["witness"] = plan.witness


def check_batch(folder, env, plans, records, deadline, digest):
    checked = run(["lake", "env", "lean", "Claims.lean"], folder, deadline, env)
    if checked.returncode:
        if "Claims.lean:" not in checked.stdout or "error" not in checked.stdout:
            raise BackendError("Lean invocation failed: " + checked.stdout[-700:])
        # A single failed declaration must not poison other claims. Recheck
        # subsets from scratch under the original deadline, never partial stdout.
        if len(plans) > 1:
            middle = len(plans) // 2
            for subset in (plans[:middle], plans[middle:]):
                check_batch(folder, env, subset, records, deadline, project(folder, subset))
        else:
            records[plans[0].name]["reason"] = "Lean could not close the proof: " + checked.stdout[:700]
        return
    for plan in plans:
        axioms = audit(checked.stdout, plan.name)
        evidence = dict(declaration=plan.name, axioms=axioms, module_sha256=digest)
        accept(records[plan.name], plan, evidence)


def proof_keys(folder, plans, version):
    """Fingerprint the exact shared Lean context and each independent theorem."""
    source = (folder / "Claims.lean").read_text(encoding="utf-8")
    declarations = "\n".join(p.source() for p in plans)
    if not source.endswith(declarations):
        return {}  # Cannot isolate declarations in a modified module.
    context = [__version__, TARGET, sorted(ALLOWED), version,
               [(folder / f).read_text(encoding="utf-8") for f in PROJECT_FILES],
               source[:-len(declarations)]]
    prefix = hashlib.sha256(json.dumps(context).encode()).digest()
    # Generated declarations use only the shared library, never other claims.
    # Renumbering after an insertion must not change a theorem's identity.
    return {p.name: hashlib.sha256(prefix + replace(p, name="claim_1").source().encode()).hexdigest()
            for p in plans if p.outcome == "VERIFIED"}


def verify_file(path, params=None, timeout=30, *, use_cache=True):
    """Check the current expansion, optionally replaying every proof from scratch."""
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("timeout must be finite and positive")
    return verify_prepared(path, *prepare(path, params), timeout, use_cache=use_cache)


def verify_prepared(path, report, plans, timeout=30, *, use_cache=True):
    """Run the same checker for explicit and advisory verification."""
    if not plans:
        return summary(report)
    deadline = time.monotonic() + timeout
    records = {r["id"]: r for r in report["claims"]}
    try:
        with tempfile.TemporaryDirectory(prefix="terek-proof-") as tmp:
            folder = Path(tmp)
            digest = project(folder, plans)
            report["module_sha256"] = digest
            env, version = backend(path, folder, deadline)
            keys = proof_keys(folder, plans, version) if use_cache else {}
            pending = []
            for plan in plans:
                key = keys.get(plan.name)
                evidence = proof_cache.lookup(key, ALLOWED) if key else None
                if evidence is None:
                    pending.append(plan)
                    continue
                accept(records[plan.name], plan, evidence)
            if pending:
                if len(pending) != len(plans):
                    digest = project(folder, pending)
                check_batch(folder, env, pending, records, deadline, digest)
                for plan in pending:
                    record = records[plan.name]
                    if plan.name in keys and record["status"] == "VERIFIED":
                        proof_cache.store(keys[plan.name], record["evidence"])
    except TimeoutError:
        for plan in plans:
            if not records[plan.name]["evidence"]:
                records[plan.name]["reason"] = "Lean time budget exhausted"
    except (BackendError, OSError) as exc:
        report["error"] = str(exc)
        for plan in plans:
            r = records[plan.name]
            if not r["evidence"]:
                r["reason"] = str(exc)
    return summary(report)
