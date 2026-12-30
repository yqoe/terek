"""Live-reload MuJoCo visualizer for Terek (.terek) files.

Usage:
    python3 -m terek.viewer examples/quadruped.terek [--param key=val ...]
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Any, Dict, List, Optional, Tuple, Union

from . import TerekCompileError, CompileResult, Compiler


def snapshot_mtimes(paths: List[str]) -> Dict[str, Optional[float]]:
    out: Dict[str, Optional[float]] = {}
    for p in paths:
        try:
            out[p] = os.path.getmtime(p)
        except OSError:
            out[p] = None
    return out


def format_summary(res: CompileResult) -> str:
    mf = res.manifest
    count = res.unchecked_claims
    claims = f", {count} verification claim{'s' if count != 1 else ''}" if count else ""
    return (
        f"[terek] model '{mf.get('model', '?')}': "
        f"{len(mf.get('bodies', []))} bodies, "
        f"{len(mf.get('joints', []))} joints, "
        f"{len(mf.get('actuators', []))} actuators, "
        f"{len(mf.get('sensors', []))} sensors, "
        f"{len(res.source_map)} source-map entries{claims}"
    )


def _capture_camera(viewer: Any) -> Optional[Tuple[Any, float, float, float]]:
    try:
        cam = viewer.cam
        return (
            tuple(float(x) for x in cam.lookat),
            float(cam.distance),
            float(cam.azimuth),
            float(cam.elevation),
        )
    except Exception:
        return None


def _restore_camera(viewer: Any, state: Optional[Tuple[Any, float, float, float]]) -> None:
    if state is None:
        return
    try:
        lookat, distance, azimuth, elevation = state
        viewer.cam.lookat[:] = lookat
        viewer.cam.distance = distance
        viewer.cam.azimuth = azimuth
        viewer.cam.elevation = elevation
    except Exception:
        pass


def try_compile(
    path: Union[str, os.PathLike[str]],
    compiler: Compiler,
) -> Tuple[Optional[CompileResult], Optional[str]]:
    try:
        return compiler.compile(path), None
    except TerekCompileError as exc:
        return None, exc.diagnostics


def run_preview(
    path: Union[str, os.PathLike[str]],
    params: Optional[Dict[str, Any]] = None,
    poll_interval: float = 0.25,
    dry_run: bool = False,
    *, verify: bool = True,
) -> int:
    compiler = Compiler(params)
    res, err = try_compile(path, compiler)
    if res is None:
        print(err, file=sys.stderr)
        return 1

    print(format_summary(res), flush=True)
    live = None
    if verify:
        from .advisory import Advisory, notify
        live = Advisory()
        notify(compiler, path, live=live, one_shot=dry_run)
    if dry_run:
        return 0

    try:
        import mujoco  # type: ignore
        import mujoco.viewer  # type: ignore
    except ImportError:
        print(
            "error: MuJoCo Python bindings are not installed. "
            "Run `pip install mujoco` to launch the live-reload viewer.",
            file=sys.stderr,
        )
        return 1

    deps = list(res.dependencies) or [str(os.path.abspath(path))]
    last_mtimes = snapshot_mtimes(deps)

    model = mujoco.MjModel.from_xml_string(res.xml)
    data = mujoco.MjData(model)
    viewer = mujoco.viewer.launch_passive(model, data)

    print(f"[terek] watching {len(deps)} file(s); close viewer or Ctrl+C to exit.")
    try:
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(max(0.01, min(poll_interval, model.opt.timestep * 8)))

            cur_mtimes = snapshot_mtimes(deps)
            if cur_mtimes != last_mtimes:
                if live:
                    live.invalidate()
                compiler = Compiler(params)
                new_res, new_err = try_compile(path, compiler)
                if new_res is None:
                    print("[terek] reload failed (keeping previous model):\n" + str(new_err), file=sys.stderr)
                    last_mtimes = cur_mtimes
                    continue
                try:
                    new_model = mujoco.MjModel.from_xml_string(new_res.xml)
                    new_data = mujoco.MjData(new_model)
                except Exception as exc:
                    print(f"[terek] MuJoCo load error (keeping previous model): {exc}", file=sys.stderr)
                    last_mtimes = cur_mtimes
                    continue

                cam_state = _capture_camera(viewer)
                viewer.close()
                model, data = new_model, new_data
                viewer = mujoco.viewer.launch_passive(model, data)
                _restore_camera(viewer, cam_state)
                deps = list(new_res.dependencies) or [str(os.path.abspath(path))]
                last_mtimes = snapshot_mtimes(deps)
                print(format_summary(new_res), flush=True)
                if live:
                    notify(compiler, path, live=live)
    except KeyboardInterrupt:
        pass
    finally:
        if live:
            live.invalidate()
        try:
            viewer.close()
        except Exception:
            pass
    return 0


def _parse_params(raw_list: Optional[List[str]]) -> Dict[str, str]:
    out: Dict[str, str] = {}
    for item in raw_list or []:
        if "=" not in item:
            raise SystemExit(f"invalid --param '{item}' (expected key=value)")
        k, v = item.split("=", 1)
        out[k.strip()] = v.strip()
    return out


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Live-reload MuJoCo viewer for Terek (.terek) files")
    parser.add_argument("file", help="Path to .terek file")
    parser.add_argument("--param", action="append", help="Override param key=value (repeatable)")
    parser.add_argument("--poll-interval", type=float, default=0.25, help="File watch interval in seconds")
    parser.add_argument("--dry-run", action="store_true", help="Compile and print summary without opening GUI")
    parser.add_argument("--no-verify", action="store_true", help="skip advisory Lean checks")
    args = parser.parse_args(argv)
    return run_preview(
        args.file,
        params=_parse_params(args.param),
        poll_interval=args.poll_interval,
        dry_run=args.dry_run,
        verify=not args.no_verify,
    )


if __name__ == "__main__":
    raise SystemExit(main())
