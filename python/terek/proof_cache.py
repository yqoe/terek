"""Private, disposable receipts for successful Lean axiom audits."""
from __future__ import annotations

import hashlib
import json
import os
import re
import stat
import tempfile
from pathlib import Path


def directory():
    # A model checkout must never be able to supply its own proof receipts.
    uid = os.getuid() if hasattr(os, "getuid") else None
    root = Path(tempfile.gettempdir()) / f"terek-proofs-{uid}"
    root.mkdir(mode=0o700, exist_ok=True)
    info = root.lstat()
    if not stat.S_ISDIR(info.st_mode) or (
            uid is not None and (info.st_uid != uid or info.st_mode & 0o077)):
        raise OSError("unsafe proof cache directory")
    return root


def checksum(key, evidence):
    data = json.dumps([key, evidence], sort_keys=True).encode()
    return hashlib.sha256(data).hexdigest()


def lookup(key, allowed):
    try:
        path = directory() / key
        info = path.lstat()
        if not stat.S_ISREG(info.st_mode) or info.st_size > 4096:
            return None
        entry = json.loads(path.read_bytes())
        evidence = entry["evidence"]
        if (entry["checksum"] == checksum(key, evidence)
                and set(evidence) == {"axioms", "declaration", "module_sha256"}
                and re.fullmatch(r"claim_[0-9]+", evidence["declaration"])
                and re.fullmatch(r"[0-9a-f]{64}", evidence["module_sha256"])
                and isinstance(evidence["axioms"], list)
                and set(evidence["axioms"]) <= allowed):
            return dict(evidence, cached=True)
    except (OSError, ValueError, TypeError, KeyError, RecursionError):
        pass
    return None


def store(key, evidence):
    try:
        root = directory()
        tmp = tempfile.NamedTemporaryFile(dir=root, delete=False)
        path = Path(tmp.name)
        try:
            with tmp:
                data = dict(evidence=evidence, checksum=checksum(key, evidence))
                tmp.write(json.dumps(data).encode())
            path.replace(root / key)
        finally:
            path.unlink(missing_ok=True)
    except OSError:
        pass  # A read-only or full filesystem must not change a verdict.
