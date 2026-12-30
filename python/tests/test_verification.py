"""No backend required by default. Set TEREK_TEST_LEAN=1 for actual kernel checks."""
import contextlib
import io
import json
import os
import re
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import terek
from terek import verification as backend
from terek.cli import main

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
LEG = (EXAMPLES / "quadruped.terek").read_text()
SLIDE = (EXAMPLES / "slider.terek").read_text()
STATIC = """
Model("balls") {
    World {
        let a = Sphere(radius: 5.mm).name("a").raw(contype: 0, conaffinity: 0)
        let b = Sphere(radius: 5.mm).name("b").at(x: 6.mm, y: 8.mm)
    }
    Verify {
        assert(clearance(a,b) >= 0.mm)
        assert(noCollision(a,b))
    }
}
"""


def mirrored():
    binding = '            let fr = Leg(front: 1.0, side: 1.0).prefix("fr").mirrored(.y)'
    src = LEG.replace(binding, "").replace("            Verify", binding + "\n            Verify")
    return src.replace("fl.", "fr.")


class TemporaryModel(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.source = self.root / "robot.terek"
        self.cache = self.root / "receipts"
        self.cache.mkdir()
        storage = patch("terek.proof_cache.directory", return_value=self.cache)
        storage.start()
        self.addCleanup(storage.stop)

    def write(self, src):
        self.source.write_text(src)
        return self.source

    def export(self, src, params=None):
        return terek.export_lean(self.write(src), self.root / "export", params)


class TestCollection(TemporaryModel):
    def test_exact_and_scoped(self):
        with patch("subprocess.run", side_effect=AssertionError):
            result = terek.compile_str(LEG, verify=False)
            self.assertEqual(result.unchecked_claims, 1)
            self.assertIn("-2.094395", result.xml)
            meta = self.export(LEG)
            claim = meta["claims"][0]
            self.assertEqual(claim["status"], "UNKNOWN")
            self.assertEqual(claim["reductions"][0]["constants"], ["1/4", "1/4"])
            self.assertEqual([d["joint"] for d in claim["domain"]], ["fl_hip_pitch", "fl_knee_pitch"])
            self.assertIn("-2 * π / 3", claim["statement"])
            changed = self.export(LEG, {"thighLen": "0.200000000001.m"})
            self.assertNotEqual(meta["module_sha256"], changed["module_sha256"])
            self.assertIn("200000000001", changed["claims"][0]["statement"])
            self.assertTrue(self.export(mirrored())["claims"][0]["reductions"][0]["reflected_y"])
            self.assertEqual(self.export(SLIDE.replace("60.mm", "(30 + 30).mm"))["claims"][0]
                             ["domain"][0]["high"], "3/50")

    def test_no_executable_model_text(self):
        src = SLIDE.replace('"slider"', r'"injected\naxiom evil : False"')
        self.export(src)
        module = (self.root / "export/Claims.lean").read_text()
        self.assertNotIn("evil", module)
        self.assertNotIn("sorry", module)

    def test_invalid_claims(self):
        for old, new in [
            ("limits(carriage.travel)", "limits(carriage.travel), limits(carriage.travel)"),
            ("limits(carriage.travel)", "atJoint(carriage.travel, 90.mm)"),
            ("limits(carriage.travel)", "within(carriage.travel, 0.mm ..< 1.mm)"),
            ("limits(carriage.travel)", "within(carriage.travel, 2.mm ... 1.mm)"),
            ("limits(carriage.travel)", "atJoint(carriage.travel, 1.deg)"),
            ("carriage.tip", "carriage.missing"),
            ("5.mm)", "5.deg)"),
            ("5.mm)", "rng(1).uniform(0,1))"),
            ("5.mm)", 'load_csv("file"))'),
            ("assert(", "let unused = 1 assert("),
            ("0.mm ... travelLimit", "0.mm ..< travelLimit"),
        ]:
            with self.subTest(new=new), self.assertRaises(terek.TerekCompileError):
                terek.compile_str(SLIDE.replace(old, new))

    def test_unsupported(self):
        for src in [
            LEG.replace('Site("foot")\n                .at(z:', 'Site("foot")\n                .at(x: 1.mm, z:'),
            LEG.replace('axis: .y', 'axis: .z'),
            LEG.replace('.damping(0.8)', '.raw(ref: 0.01)'),
            LEG.replace('.damping(0.8)', '.at(z: 3.mm)'),
            LEG.replace(', limits(fl.knee.pitch)', ''),
            SLIDE.replace("assert(", "assume(carriage.travel > 60.mm) assert("),
            SLIDE.replace("ForAll", "Exists").replace("assert(", "assert(clearance(carriage.tip, stop) < 1.mm) assert("),
            SLIDE.replace("20.mm", "sqrt(400).mm"),
            SLIDE.replace("Sphere(radius: 20.mm)", "Box(size: [1,1,1])"),
        ]:
            with self.subTest(src=src[:40]), patch("subprocess.run", side_effect=AssertionError):
                r = terek.verify_file(self.write(src))
                self.assertEqual(r["exit_code"], 3)
                self.assertEqual(r["claims"][0]["status"], "UNKNOWN")
                self.assertIsNone(r["claims"][0]["evidence"])

    def test_fail_closed(self):
        self.write(LEG)
        with patch.object(backend, "backend", return_value=({}, "test toolchain")):
            with patch.object(backend, "run", side_effect=TimeoutError):
                self.assertEqual(terek.verify_file(self.source)["exit_code"], 3)
            for code, text in [(1, "failed"), (0, ""), (0, "'audit_claim_1' depends on axioms: [sorryAx]"),
                               (0, "'audit_claim_1' depends on axioms: [unexpected]"),
                               (0, "'other' depends on axioms: [propext]")]:
                with self.subTest(text=text), patch.object(backend, "run", return_value=
                                                         subprocess.CompletedProcess([], code, text)):
                    r = terek.verify_file(self.source)
                    self.assertEqual(r["exit_code"], 2)
                    self.assertEqual(r["status"], "UNKNOWN")
        with patch.dict(os.environ, TEREK_LEAN_PROJECT=str(self.root / "absent")):
            self.assertEqual(terek.verify_file(self.source)["exit_code"], 2)

    def test_no_claims(self):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(main(["verify", str(self.write('Model("none") {}')), "--json"]), 2)
        self.assertIn("no assertions", json.loads(out.getvalue())["error"])


class TestProofCache(TemporaryModel):
    def setUp(self):
        super().setUp()
        self.batches = []

        def audit_batch(command, folder, deadline, env):
            source = (folder / "Claims.lean").read_text()
            names = re.findall(r"^#print axioms audit_(claim_\d+)$", source, re.M)
            self.batches.append(names)
            output = "".join(f"'audit_{name}' depends on axioms: [propext]\n" for name in names)
            return subprocess.CompletedProcess(command, 0, output)

        # Isolated from real receipts, including in runs with Lean installed.
        setup = patch.object(backend, "backend", return_value=({}, "test toolchain"))
        run = patch.object(backend, "run", side_effect=audit_batch)
        self.setup_backend = setup.start()
        self.addCleanup(setup.stop)
        run.start()
        self.addCleanup(run.stop)

    def test_relevant_changes_and_advisory_reuse(self):
        from terek import advisory
        self.write(LEG)
        self.assertEqual(terek.verify_file(self.source)["status"], "VERIFIED")
        self.write(LEG.replace("#3498db", "#abcdef"))
        report, plans = backend.prepare(self.source, {"hipGear": "80"})
        self.assertEqual(advisory.check(self.source, report, plans), [])
        self.assertTrue(report["claims"][0]["evidence"]["cached"])
        self.assertEqual(len(self.batches), 1)
        for changed in [LEG.replace("25.cm", "26.cm", 1),
                        LEG.replace("-120.deg", "-90.deg"),
                        LEG.replace(">= 25.cm", ">= 24.cm"),
                        LEG.replace("assert(", "assume(fl.knee.pitch >= -90.deg) assert(")]:
            result = terek.verify_file(self.write(changed))
            self.assertEqual(result["status"], "VERIFIED")
            self.assertNotIn("cached", result["claims"][0]["evidence"])
        self.assertEqual(len(self.batches), 5)
        unsupported = terek.verify_file(self.write(LEG.replace("axis: .y", "axis: .z")))
        self.assertEqual(unsupported["status"], "UNKNOWN")

    def test_only_changed_claims_sent_to_lean(self):
        self.write(SLIDE)
        terek.verify_file(self.source)
        extra = SLIDE.replace("assert(", "assert(noCollision(carriage.tip, stop)) assert(")
        claims = terek.verify_file(self.write(extra))["claims"]
        self.assertTrue(claims[1]["evidence"]["cached"])
        self.assertEqual(claims[1]["id"], "claim_2")
        self.assertEqual(claims[1]["evidence"]["declaration"], "claim_1")
        claims = terek.verify_file(self.write(extra.replace(">= 5.mm", ">= 4.mm")))["claims"]
        self.assertTrue(claims[0]["evidence"]["cached"])
        self.assertEqual(self.batches, [["claim_1"], ["claim_1"], ["claim_2"]])

    def test_replay_invalid_receipts_and_changed_environment(self):
        self.write(SLIDE)
        terek.verify_file(self.source)
        receipt, = self.cache.iterdir()
        receipt.write_text('{"status":"VERIFIED"}')
        terek.verify_file(self.source)
        self.setup_backend.return_value = ({}, "different Lean build")
        terek.verify_file(self.source)
        original = backend.module
        with patch.object(backend, "module", lambda plans: "-- new library\n" + original(plans)):
            terek.verify_file(self.source)
        with contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(main(["verify", str(self.source)]), 0)
            self.assertIn("VERIFIED (cached)", out.getvalue())
            self.assertEqual(main(["verify", str(self.source), "--no-cache"]), 0)
        self.assertEqual(len(self.batches), 5)
        self.setup_backend.side_effect = backend.BackendError("missing dependency")
        self.assertEqual(terek.verify_file(self.source)["exit_code"], 2)

    def test_only_audited_successes_are_reused(self):
        self.write(SLIDE)
        for _ in range(2):
            self.assertEqual(terek.verify_file(self.source, {"travelLimit": "65.mm"})["status"],
                             "VIOLATED")
        with patch.object(backend, "run", side_effect=TimeoutError):
            self.assertEqual(terek.verify_file(self.source)["status"], "UNKNOWN")
        self.assertEqual(list(self.cache.iterdir()), [])
        self.assertEqual(len(self.batches), 2)
        with patch("terek.proof_cache.directory", side_effect=PermissionError):
            self.assertEqual(terek.verify_file(self.source)["status"], "VERIFIED")
        self.assertEqual(len(self.batches), 3)

    def test_cached_exists_keeps_witness(self):
        self.write(SLIDE.replace("ForAll", "exists"))
        first = terek.verify_file(self.source)["claims"][0]
        second = terek.verify_file(self.source)["claims"][0]
        self.assertEqual(first["witness"], second["witness"])
        self.assertTrue(second["evidence"]["cached"])
        self.assertEqual(len(self.batches), 1)


@unittest.skipUnless(os.getenv("TEREK_TEST_LEAN") == "1", "requires the pinned Mathlib cache")
class TestLean(TemporaryModel):
    def check(self, source, statuses, params=None):
        r = terek.verify_file(self.write(source), params, timeout=120)
        self.assertEqual([c["status"] for c in r["claims"]], statuses,
                         [c["reason"] for c in r["claims"]])
        for c in r["claims"]:
            if c["status"] != "UNKNOWN":
                self.assertTrue(set(c["evidence"]["axioms"]) <= backend.ALLOWED)
        return r["claims"]

    def test_legs(self):
        first = self.check(LEG, ["VERIFIED"])[0]
        with patch.object(backend, "check_batch", side_effect=AssertionError):
            second = self.check("// moved\n" + LEG, ["VERIFIED"], {"torsoMass": "7.kg"})[0]
        self.assertTrue(second["evidence"]["cached"])
        self.assertNotEqual(first["source"], second["source"])
        self.check(mirrored(), ["VERIFIED"])
        short = self.check(LEG, ["VIOLATED"], {"thighLen": "20.cm", "shinLen": "20.cm"})
        self.assertEqual(short[0]["witness"]["measurements"][0]["value_m"], "1/5")
        fail = self.check(LEG.replace(">= 25.cm", ">= 30.cm"), ["VIOLATED"])
        self.assertEqual(fail[0]["witness"]["coordinates"]["fl_knee_pitch"]["exact"], "-2/3")

    def test_slider_and_shared_existential(self):
        self.check(SLIDE, ["VERIFIED"])
        fail = self.check(SLIDE, ["VIOLATED"], {"travelLimit": "65.mm"})[0]
        self.assertEqual(fail["witness"]["coordinates"]["carriage_travel"]["exact"], "31/500")
        self.assertEqual(fail["witness"]["measurements"][0]["value_m"], "3/1000")
        src = SLIDE.replace("ForAll", "exists").replace("assert(",
            "assume(carriage.travel > 50.mm) assert(noCollision(carriage.tip, stop)) assert(")
        self.check(src, ["VERIFIED"])
        restricted = SLIDE.replace("ForAll", "forall").replace("assert(",
            "assume(carriage.travel <= 50.mm) assert(").replace(">= 5.mm", ">= 15.mm")
        self.check(restricted, ["VERIFIED"])

    def test_touching_and_disabled_contacts(self):
        self.check(STATIC, ["VERIFIED", "VIOLATED"])

    def test_kernel_rejects_wrong_statement_and_placeholder(self):
        original = backend.module
        for fake in ["theorem claim_1 : True := by trivial", "theorem claim_1 : {goal} := by sorry"]:
            def tamper(plans):
                text = original(plans)
                return text[:text.index("theorem claim_1")] + fake.format(goal=plans[0].statement) + "\n" + text[text.index("theorem audit_"):]
            with patch.object(backend, "module", tamper):
                self.check(LEG, ["UNKNOWN"])
