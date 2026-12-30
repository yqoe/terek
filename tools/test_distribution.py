"""Check release artifacts or install the identical, hash-pinned wheel from an index."""
import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import venv
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(*args, cwd):
    subprocess.run(args, check=True, cwd=cwd)


def check_index(host, release, artifacts):
    # The JSON API and simple index may lag a successful upload.
    expected = {file.name: digest(file) for file in artifacts}
    url = f"https://{host}/pypi/terek/{release}/json"
    for attempt in range(12):
        try:
            with urllib.request.urlopen(url, timeout=15) as response:
                entries = json.load(response)["urls"]
            published = {item["filename"]: item["digests"]["sha256"] for item in entries}
            if published == expected:
                return
            if not published.items() <= expected.items():
                raise RuntimeError(f"{host} has unexpected files or hashes")
        except urllib.error.HTTPError as exc:
            if exc.code != 404:
                raise
        time.sleep(5)
    raise RuntimeError(f"Could not confirm both distributions on {host}")


def smoke_test(wheel, source, release, host):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        venv.create(work / "env", with_pip=True)
        bin_dir = work / "env" / ("Scripts" if sys.platform == "win32" else "bin")
        python = bin_dir / "python"
        cli = bin_dir / "terek"
        install = [python, "-m", "pip", "--isolated", "install", "--no-cache-dir", "--no-deps"]
        if host:
            check_index(host, release, [wheel, source])
            req = work / "requirements.txt"
            req.write_text(f"terek=={release} --hash=sha256:{digest(wheel)}\n")
            for attempt in range(6):
                try:
                    run(*install, "--require-hashes", "--only-binary=:all:",
                        "--index-url", f"https://{host}/simple/", "-r", req, cwd=work)
                    break
                except subprocess.CalledProcessError:
                    if attempt == 5:
                        raise
                    time.sleep(5)
        else:
            run(*install, "--no-index", wheel, cwd=work)
        run(python, "-m", "pip", "check", cwd=work)
        run(python, "-I", "-c", "import sys, terek, importlib.metadata as md; "
            "assert terek.__version__ == md.version('terek') == sys.argv[1]", release, cwd=work)
        run(cli, "--version", cwd=work)
        sample = (ROOT / "PYPI.md").read_text(encoding="utf-8").split("```text\n")[1].split("```")[0]
        (work / "arm.terek").write_text(sample, encoding="utf-8")
        run(cli, "build", "arm.terek", "-o", "arm.xml", cwd=work)
        for model in sorted((ROOT / "examples").glob("*.terek")):
            run(cli, "check", model, "--no-verify", cwd=work)
        run(cli, "export-lean", ROOT / "examples/slider.terek", "-o", "proof", cwd=work)
        if "theorem claim_1" not in (work / "proof/Claims.lean").read_text(encoding="utf-8"):
            raise RuntimeError("Missing generated Lean theorem")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index", choices=["test.pypi.org", "pypi.org"])
    parser.add_argument("--version", help="require this exact package version")
    args = parser.parse_args()
    wheel, = (ROOT / "dist").glob("*.whl")
    source, = (ROOT / "dist").glob("*.tar.gz")
    release = wheel.name.split("-")[1]
    if args.version is not None and release != args.version:
        parser.error(f"expected {args.version!r}, built {release!r}")
    if wheel.name != f"terek-{release}-py3-none-any.whl" or source.name != f"terek-{release}.tar.gz":
        parser.error("inconsistent artifact names")
    smoke_test(wheel, source, release, args.index)
