"""Command-line tools shared by the terek entry point and python -m terek."""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

from . import TerekCompileError, __version__, Compiler
from .viewer import _parse_params, format_summary, run_preview, snapshot_mtimes


def parser():
    cli = argparse.ArgumentParser(prog="terek", description="Compile Terek models to MuJoCo MJCF")
    cli.add_argument("-V", "--version", action="version", version=f"terek {__version__}")
    commands = cli.add_subparsers(dest="command", required=True)
    for name, help_text in {
        "build": "compile to MJCF XML",
        "check": "validate a model",
        "inspect": "show control indices, sensors and dependencies",
        "watch": "rebuild on changes to source or assets",
        "verify": "check declared guarantees with Lean and Mathlib",
        "export-lean": "export a standalone Lean project and normalized model",
        "preview": "launch the live MuJoCo viewer",
    }.items():
        cmd = commands.add_parser(name, help=help_text)
        cmd.add_argument("file", type=Path)
        cmd.add_argument("--param", action="append", metavar="NAME=VALUE")
        if name in ("build", "watch"):
            cmd.add_argument("-o", "--out", type=Path, help="output XML path")
            cmd.add_argument("--source-map", type=Path)
            cmd.add_argument("--manifest", type=Path)
        if name in ("verify", "export-lean"):
            cmd.add_argument("--json", action="store_true")
        else:
            cmd.add_argument("--no-verify", action="store_true",
                             help="skip advisory Lean checks after compilation")
        if name == "export-lean":
            cmd.add_argument("-o", "--out", type=Path, required=True)
        if name == "verify":
            cmd.add_argument("--timeout", type=float, default=30)
            cmd.add_argument("--no-cache", action="store_true",
                             help="check every proof without reading or writing cached evidence")
        if name in ("preview", "watch"):
            cmd.add_argument("--poll-interval", type=float, default=0.25)
        if name == "preview":
            cmd.add_argument("--dry-run", action="store_true")
    return cli


def write_outputs(args, result):
    if args.out:
        args.out.write_text(result.xml, encoding="utf-8")
    elif args.command == "build":
        sys.stdout.write(result.xml)
    for path, value in [(args.source_map, result.source_map), (args.manifest, result.manifest)]:
        if path:
            path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def inspect_model(result):
    print(f"Model: {result.manifest['model']}")
    print(format_summary(result))
    for key, index in [("actuators", "ctrl_index"), ("sensors", "sensor_index")]:
        print(f"\n{key.title()}:")
        for entry in result.manifest[key]:
            limits = entry.get("ctrl_range")
            suffix = f" {limits}" if limits else ""
            print(f"  [{entry[index]:2}] {entry['name']:<28} {entry['kind']:<14} "
                  f"-> {entry['target']}{suffix}")
    print(f"\nDependencies ({len(result.dependencies)}):")
    for path in result.dependencies:
        print(f"  {path}")


def verification_command(args, params):
    from . import verify_file, export_lean
    try:
        if args.command == "export-lean":
            report = export_lean(args.file, args.out, params)
        else:
            if not math.isfinite(args.timeout) or args.timeout <= 0:
                raise ValueError("--timeout must be finite and positive")
            report = verify_file(args.file, params, args.timeout, use_cache=not args.no_cache)
    except (TerekCompileError, ValueError, OSError) as exc:
        report = {"status": "UNKNOWN", "exit_code": 2, "error": str(exc), "claims": []}
    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        if report.get("error"):
            print(report["error"], file=sys.stderr)
        if args.command == "export-lean" and not report.get("error"):
            print(f"Exported {args.out} ({len(report['claims'])} obligations, unchecked)")
        for c in report["claims"]:
            cached = " (cached)" if (c.get("evidence") or {}).get("cached") else ""
            print(c["status"] + cached, c["source"], c["instance"], c["target"])
            for predicate in c["predicates"]:
                print(" ", predicate["text"])
            for d in c["domain"]:
                print(f"  {d['joint']} in [{d['low']}, {d['high']}] {d['unit']}")
            if c.get("reason"):
                print(" ", c["reason"])
            if c.get("witness"):
                for name, v in c["witness"]["coordinates"].items():
                    print(f"  {name} = {v['display']}")
                for p, v in zip(c["predicates"], c["witness"]["measurements"]):
                    print(f"  {p['kind']} = {v['display']}")
    return report.get("exit_code", 0)


def main(argv=None):
    cli = parser()
    args = cli.parse_args(argv)
    params = _parse_params(args.param)
    if getattr(args, "poll_interval", 1) <= 0:
        cli.error("--poll-interval must be positive")
    if args.command in ("verify", "export-lean"):
        return verification_command(args, params)
    if args.command == "preview":
        return run_preview(args.file, params, args.poll_interval, args.dry_run, verify=not args.no_verify)
    watching = args.command == "watch"
    live = None
    deps = [str(args.file)]
    try:
        while True:
            try:
                if live:
                    live.invalidate()
                compiler = Compiler(params)
                result = compiler.compile(args.file)
                deps = result.dependencies
                for warning in result.warnings:
                    print(f"warning: {warning}", file=sys.stderr)
                if args.command in ("build", "watch"):
                    write_outputs(args, result)
                    if args.out or watching:
                        print(format_summary(result), file=sys.stderr, flush=True)
                elif args.command == "inspect":
                    inspect_model(result)
                else:
                    print("ok:", format_summary(result))
                if result.unchecked_claims and not args.no_verify:
                    sys.stdout.flush()
                    from .advisory import Advisory, notify
                    if watching and live is None:
                        live = Advisory()
                    notify(compiler, args.file, live=live, one_shot=not watching)
            except (TerekCompileError, OSError) as error:
                print(error, file=sys.stderr)
                if not watching:
                    return 1
            if not watching:
                return 0
            previous = snapshot_mtimes(deps)
            while snapshot_mtimes(deps) == previous:
                time.sleep(args.poll_interval)
    except KeyboardInterrupt:
        return 0
    finally:
        if live:
            live.invalidate()
