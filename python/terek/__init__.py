"""Terek — A declarative language for robotics."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any, Dict, Optional, Tuple, Union

from .compiler import CompileResult, Compiler
from .syntax import TerekCompileError

__all__ = [
    "TerekCompileError",
    "CompileResult",
    "compile_file",
    "compile_str",
    "load",
    "load_with_manifest",
    "preview",
    "verify_file",
    "export_lean",
]

__version__ = "0.4.0a1"


def _compile(path, params, verify, source=None):
    compiler = Compiler(params)
    result = compiler.compile(path, source)
    if verify and result.unchecked_claims:
        from .advisory import notify
        notify(compiler, path)
    return result


def compile_file(
    path: Union[str, os.PathLike[str]],
    params: Optional[Dict[str, Any]] = None,
    *, verify: bool = True,
) -> CompileResult:
    """Compile a `.terek` file to MJCF XML, source map, and control manifest."""
    return _compile(path, params, verify)


def compile_str(
    source: str,
    name: str = "<string>",
    base_dir: Optional[Union[str, os.PathLike[str]]] = None,
    params: Optional[Dict[str, Any]] = None,
    *, verify: bool = True,
) -> CompileResult:
    """Compile an in-memory Terek source string."""
    return _compile(Path(base_dir or ".") / name, params, verify, source)


def load(
    path: Union[str, os.PathLike[str]],
    params: Optional[Dict[str, Any]] = None,
    *, verify: bool = True,
) -> Any:
    """Compile a `.terek` file and return a `mujoco.MjModel`."""
    model, _ = load_with_manifest(path, params=params, verify=verify)
    return model


def load_with_manifest(
    path: Union[str, os.PathLike[str]],
    params: Optional[Dict[str, Any]] = None,
    *, verify: bool = True,
) -> Tuple[Any, CompileResult]:
    """Compile a `.terek` file and return `(mujoco.MjModel, CompileResult)`."""
    res = compile_file(path, params=params, verify=verify)
    try:
        import mujoco  # type: ignore
    except ImportError as exc:
        raise ImportError(
            "MuJoCo Python bindings are not installed. "
            "Install them with `pip install mujoco` (or `pip install --pre 'terek[mujoco]'`)."
        ) from exc
    model = mujoco.MjModel.from_xml_string(res.xml)
    return model, res


def preview(
    path: Union[str, os.PathLike[str]],
    params: Optional[Dict[str, Any]] = None,
    poll_interval: float = 0.25,
    *, verify: bool = True,
) -> None:
    """Launch the live-reload MuJoCo viewer for a `.terek` file."""
    from .viewer import run_preview

    run_preview(path, params=params, poll_interval=poll_interval, verify=verify)


def export_lean(path, out_dir, params=None):
    """Write a pinned Lake project without requiring Lean."""
    from .verification import export_lean as export
    return export(path, out_dir, params)


def verify_file(path, params=None, timeout=30, *, use_cache=True):
    """Return machine-checked results for one concrete model expansion."""
    from .verification import verify_file as verify
    return verify(path, params, timeout, use_cache=use_cache)
