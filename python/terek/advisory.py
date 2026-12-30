"""Best-effort post-build verification. Only explicit verify jobs gate success."""
from __future__ import annotations

import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import threading
from collections import deque
from dataclasses import asdict
from pathlib import Path

from . import verification
from .proofs import Plan


def diagnostics(report):
    if report.get("error"):
        return [f"verification unavailable: {report['error']}"]
    warnings = []
    for claim in report["claims"]:
        if claim["status"] == "VERIFIED":
            continue
        predicates = " and ".join(p["text"] for p in claim["predicates"])
        message = f"{claim['status']} {claim['source']} ({claim['instance']}) {predicates}"
        witness = claim.get("witness")
        if witness:
            values = [f"{name} = {v['display']}" for name, v in witness["coordinates"].items()]
            values.extend(f"{p['kind']} = {m['display']}" for p, m in
                          zip(claim["predicates"], witness["measurements"]))
            message += "\n  " + ", ".join(values)
        elif claim.get("reason"):
            message += "\n  " + claim["reason"].splitlines()[0]
        warnings.append(message)
    return warnings


def warn(message):
    try:
        print(f"[terek] warning: {message}", file=sys.stderr, flush=True)
    except (OSError, ValueError):
        pass  # A closed diagnostic stream cannot invalidate an emitted model.


def check(path, report, plans):
    try:
        return diagnostics(verification.verify_prepared(path, report, plans))
    except Exception as exc:
        return [f"verification unavailable: {exc}"]


def detach(path, report, plans):
    """Let a one-shot command exit without holding the caller's pipes open."""
    try:
        mode = os.fstat(sys.stderr.fileno()).st_mode
        direct = stat.S_ISCHR(mode) or stat.S_ISREG(mode)
    except (AttributeError, OSError, ValueError):
        direct = False

    # Send data through an anonymous file, not the argument list or a blocking
    # pipe. The worker never reopens model files or consults mutable parameters.
    with tempfile.TemporaryFile(mode="w+", encoding="utf-8") as payload:
        json.dump([str(path), report, [asdict(p) for p in plans], not direct], payload)
        payload.seek(0)
        log = None if direct else tempfile.NamedTemporaryFile(
            prefix="terek-verification-", suffix=".log", delete=False)
        try:
            proc = subprocess.Popen(
                [sys.executable, "-m", "terek.advisory"], stdin=payload,
                stdout=subprocess.DEVNULL, stderr=sys.stderr if direct else log,
                start_new_session=True,
            )
        except OSError:
            if log:
                log.close()
                Path(log.name).unlink(missing_ok=True)
            raise
        if log:
            log.close()
        # Reap the child if main() is called in a long-lived interpreter.
        threading.Thread(target=proc.wait, daemon=True).start()
        if log:
            print(f"[terek] checking in background. See {log.name}", file=sys.stderr)


class Advisory:
    """Serialize Python checks. Live sessions discard superseded revisions."""

    def __init__(self):
        self.revision = 0
        self.pending = deque()
        self.running = False
        self.lock = threading.Lock()

    def invalidate(self):
        with self.lock:
            self.revision += 1
            self.pending.clear()

    def schedule(self, path, report, plans):
        with self.lock:
            job = (self.revision, path, report, plans)
            if not self.pending or self.pending[-1] != job:
                self.pending.append(job)
            if not self.running:
                threading.Thread(target=self._work, daemon=True).start()
                self.running = True

    def _work(self):
        while True:
            with self.lock:
                if not self.pending:
                    self.running = False
                    return
                revision, path, report, plans = self.pending.popleft()
            messages = check(path, report, plans)
            with self.lock:
                if revision != self.revision:
                    continue
            for message in messages:
                warn(message)


_python_checks = Advisory()


def notify(compiler, path, *, live=None, one_shot=False):
    """Called only after successful compilation and any required output writes."""
    if not compiler.claims:
        return
    try:
        if not shutil.which("lean") or not shutil.which("lake"):
            warn("verification skipped. Install Lean 4.36.0 and Lake, then run 'terek verify'.")
            return
        path = Path(path).resolve()
        try:
            verification.packages(path)
        except verification.BackendError as exc:
            warn(f"verification skipped. {exc}")
            return
        report, plans = verification.prepare_compiled(compiler)
        if not plans:
            for message in diagnostics(report):
                warn(message)
        elif one_shot:
            detach(path, report, plans)
        else:
            (live or _python_checks).schedule(path, report, plans)
    except Exception as exc:
        warn(f"verification skipped: {exc}")


def main():
    path, report, plans, log = json.load(sys.stdin)
    messages = check(path, report, [Plan(**p) for p in plans])
    for message in messages:
        warn(message)
    if log and not messages:
        print("[terek] VERIFIED", file=sys.stderr)


if __name__ == "__main__":
    main()
