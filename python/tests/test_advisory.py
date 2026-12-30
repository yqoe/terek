"""Post-compilation checks must never determine the success of a build."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import xml.etree.ElementTree as ET
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch

import terek
from terek import advisory, verification
from terek.cli import main

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
SLIDER = str(EXAMPLES / "slider.terek")
ARM = str(EXAMPLES / "mounted_arm.terek")


class TestAdvisory(unittest.TestCase):
    def test_missing_lean_after_xml(self):
        output = io.StringIO()
        with redirect_stdout(output), redirect_stderr(output), \
                patch.object(advisory.shutil, "which", return_value=None), \
                patch.object(advisory, "detach") as launch:
            self.assertEqual(main(["build", SLIDER]), 0)
            launch.assert_not_called()
        self.assertLess(output.getvalue().index("</mujoco>"), output.getvalue().index("Install Lean"))

    def test_no_backend_probe_without_claims_or_when_disabled(self):
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()) as err, \
                patch.object(advisory.shutil, "which") as probe:
            self.assertEqual(main(["build", ARM]), 0)
            for cmd in ("build", "inspect", "check"):
                self.assertEqual(main([cmd, SLIDER, "--no-verify"]), 0)
            self.assertEqual(main(["preview", SLIDER, "--dry-run", "--no-verify"]), 0)
            self.assertEqual(terek.compile_file(SLIDER, verify=False).unchecked_claims, 1)
            probe.assert_not_called()
            self.assertEqual(err.getvalue(), "")

    def test_outputs_ready_before_launch_and_worker_errors_are_advisory(self):
        with tempfile.TemporaryDirectory() as folder:
            xml, manifest, mapping = (Path(folder, name) for name in ("x.xml", "m.json", "s.json"))
            observed = []

            def unavailable(path, report, plans):
                observed.append((ET.parse(xml).getroot().tag, json.loads(manifest.read_text())["model"],
                                 len(json.loads(mapping.read_text())), plans[0].outcome))
                raise OSError("cannot start worker")

            with patch.object(advisory.shutil, "which", return_value="found"), \
                    patch.object(verification, "packages"), patch.object(advisory, "detach", unavailable), \
                    redirect_stderr(io.StringIO()) as err:
                code = main(["build", SLIDER, "--param", "travelLimit=65.mm", "-o", str(xml),
                             "--manifest", str(manifest), "--source-map", str(mapping)])
            self.assertEqual(code, 0)
            self.assertEqual(observed, [("mujoco", "slider", 4, "VIOLATED")])
            self.assertIn("cannot start worker", err.getvalue())
            self.assertNotIn("VIOLATED", err.getvalue())  # Candidate alone is insufficient.

    def test_missing_mathlib_and_strict_verify(self):
        with patch.dict(os.environ, TEREK_LEAN_PROJECT="/nonexistent/terek-cache"), \
                patch.object(advisory.shutil, "which", return_value="found"), \
                redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()) as err:
            self.assertEqual(main(["preview", SLIDER, "--dry-run"]), 0)
            self.assertIn("Mathlib", err.getvalue())
            self.assertEqual(main(["verify", SLIDER]), 2)

    def test_python_returns_while_check_pending(self):
        release, started, done = threading.Event(), threading.Event(), threading.Event()
        def slow_check(*args):
            started.set()
            release.wait(5)
            return ["UNKNOWN proof timed out"]

        with patch.object(advisory.shutil, "which", return_value="found"), \
                patch.object(verification, "packages"), patch.object(advisory, "check", slow_check), \
                patch.object(advisory, "warn", side_effect=lambda _: done.set()) as warn:
            try:
                result = terek.compile_str(Path(SLIDER).read_text())
                self.assertTrue(started.wait(2))
                self.assertFalse(done.is_set())
                self.assertIn("</mujoco>", result.xml)
            finally:
                release.set()
            self.assertTrue(done.wait(2))
            warn.assert_called_once_with("UNKNOWN proof timed out")

    def test_live_checks_drop_obsolete_revisions(self):
        live = advisory.Advisory()
        release, started, done = threading.Event(), threading.Event(), threading.Event()
        def slow_check(path, report, plans):
            started.set()
            release.wait(5)
            return [path]

        with patch.object(advisory, "check", slow_check), \
                patch.object(advisory, "warn", side_effect=lambda _: done.set()) as warn:
            live.schedule("old", {}, [])
            try:
                self.assertTrue(started.wait(2))
                live.invalidate()
                live.schedule("new", {}, [])
            finally:
                release.set()
            self.assertTrue(done.wait(2))
            warn.assert_called_once_with("new")

    def test_only_non_successes_are_reported(self):
        report, plans = verification.prepare(SLIDER, {})
        claim = report["claims"][0]
        claim.update(status="VERIFIED", reason=None)
        self.assertEqual(advisory.diagnostics(report), [])
        with patch.object(verification, "backend", return_value=({}, "test toolchain")), \
                patch.object(verification, "run", side_effect=TimeoutError):
            messages = advisory.check(SLIDER, *verification.prepare(SLIDER, {}))
        self.assertIn("UNKNOWN", messages[0])
        self.assertIn("time budget", messages[0])

    @unittest.skipUnless(os.getenv("TEREK_TEST_LEAN") == "1", "requires the pinned Mathlib cache")
    def test_real_detached_failure_with_captured_pipes(self):
        with tempfile.TemporaryDirectory() as folder:
            xml = Path(folder, "slider.xml")
            source = Path(folder, "slider.terek")
            source.write_text(Path(SLIDER).read_text())
            proc = subprocess.run([sys.executable, "-m", "terek", "build", str(source),
                                   "--param", "travelLimit=65.mm", "-o", str(xml)],
                                  timeout=5, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertEqual(ET.parse(xml).getroot().tag, "mujoco")
            source.unlink()
            log = Path(proc.stderr.split("See ")[-1].strip())
            self.assertTrue(log.name.startswith("terek-verification-"), proc.stderr)
            self.addCleanup(log.unlink, missing_ok=True)
            deadline = time.monotonic() + 40
            while not log.read_text() and time.monotonic() < deadline:
                time.sleep(0.1)
            message = log.read_text()
            self.assertIn("VIOLATED", message)
            self.assertIn("carriage_travel = 62 mm", message)
            self.assertIn("clearance = 3 mm", message)
