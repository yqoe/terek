# Releasing Terek

Set `__version__` in `python/terek/__init__.py` and use a new PEP 440
version for each release. The CLI and package metadata read that value.
Review the package description in [PYPI.md](PYPI.md).

## Local checks

Use a fresh checkout or an empty `dist/` directory. In a virtual environment
with the [Lean dependencies](LEAN_VERIFICATION.md#setup) prepared, run

```sh
python -m pip install build twine
python -m build
python -m twine check --strict dist/*
python tools/test_distribution.py
python -m pip install '.[mujoco]'
TEREK_TEST_LEAN=1 python -m unittest discover -s python/tests -v
```

## Publishing

Configure a GitHub Trusted Publisher for `terek` on each index. Use owner
`yqoe`, repository `terek`, and workflow filename `release.yml`.

| Index | GitHub environment |
| --- | --- |
| [TestPyPI](https://test.pypi.org/manage/account/publishing/) | `testpypi` |
| [PyPI](https://pypi.org/manage/account/publishing/) | `pypi` |

Pushes to `main` run the package checks. To publish, start
[Terek release](https://github.com/yqoe/terek/actions/workflows/release.yml)
on `main` with the exact version. This manual run publishes to **both indexes**
in order. Only the two upload jobs receive permission to request an identity token.

The workflow builds once, runs the test suites and uploads to TestPyPI. It
checks both distribution hashes and installs the exact wheel from TestPyPI
in a clean environment. The PyPI job depends on that test and uses the
same build artifacts. A final job checks the PyPI install.

If a step fails after upload, inspect the index and rerun the failed jobs
from the same run to preserve the tested artifacts. Never replace an uploaded
file. If the package needs changes, choose a new version.
