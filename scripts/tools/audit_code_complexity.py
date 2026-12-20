#!/usr/bin/env python3
"""Automated complexity & LOC budget gate for the cut50try Clean-Room kernel."""

import ast
import json
import os
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import yaml

SLIM_LOC_BUDGET = 3800
SLIM_MAX_MODULES = 9
SLIM_MAX_PARAMS = 55


def count_effective_loc(path: Path) -> Tuple[int, int]:
    """Return (total_lines, non_empty_non_comment_lines)."""
    text = path.read_text(encoding="utf-8", errors="replace")
    lines = text.splitlines()
    eff = 0
    for ln in lines:
        s = ln.strip()
        if s and not s.startswith("#"):
            eff += 1
    return len(lines), eff


def max_cyclomatic_in_file(path: Path) -> int:
    try:
        tree = ast.parse(path.read_text(encoding="utf-8"))
    except SyntaxError:
        return -1
    worst = 1
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            score = 1
            for child in ast.walk(node):
                if isinstance(
                    child,
                    (ast.If, ast.For, ast.While, ast.With, ast.ExceptHandler, ast.IfExp),
                ):
                    score += 1
                elif isinstance(child, ast.BoolOp):
                    score += max(0, len(child.values) - 1)
            worst = max(worst, score)
    return worst


def audit_repo(ws: Path) -> Dict[str, object]:
    slim_dir = ws / "src/lste_topo_access/scripts/slim"
    slim_entries = [
        ws / "src/lste_topo_access/scripts/lste_slim_navigator.py",
        ws / "src/lste_core/scripts/lste_slim_safety_mux.py",
    ]
    slim_files: List[Path] = []
    if slim_dir.is_dir():
        for p in sorted(slim_dir.glob("*.py")):
            if p.name != "__init__.py":
                slim_files.append(p)
    for ep in slim_entries:
        if ep.is_file():
            slim_files.append(ep)

    module_stats = []
    slim_total_lines = 0
    slim_eff_lines = 0
    for p in slim_files:
        tot, eff = count_effective_loc(p)
        cc = max_cyclomatic_in_file(p)
        slim_total_lines += tot
        slim_eff_lines += eff
        module_stats.append(
            {
                "path": str(p.relative_to(ws)),
                "total_lines": tot,
                "effective_loc": eff,
                "max_cyclomatic": cc,
            }
        )

    # Measure legacy runtime python LOC in src/lste_topo_access/scripts + lste_core/scripts
    legacy_files = 0
    legacy_lines = 0
    slim_set = {p.resolve() for p in slim_files}
    if slim_dir.is_dir():
        slim_set.add((slim_dir / "__init__.py").resolve())
    for base in (ws / "src/lste_topo_access/scripts", ws / "src/lste_core/scripts"):
        if not base.is_dir():
            continue
        for p in base.rglob("*.py"):
            if "__pycache__" in p.parts or "test" in p.parts:
                continue
            if p.resolve() in slim_set:
                continue
            legacy_files += 1
            legacy_lines += len(p.read_text(encoding="utf-8", errors="replace").splitlines())

    slim_yaml = ws / "scripts/config/slim_defaults.yaml"
    slim_param_count = 0
    if slim_yaml.is_file():
        loaded = yaml.safe_load(slim_yaml.read_text(encoding="utf-8")) or {}
        if isinstance(loaded, dict):
            slim_param_count = len(loaded)

    legacy_yaml = ws / "scripts/config/pipeline_defaults.yaml"
    legacy_param_count = 0
    if legacy_yaml.is_file():
        for ln in legacy_yaml.read_text(encoding="utf-8").splitlines():
            s = ln.strip()
            if s and not s.startswith("#") and ":" in s:
                legacy_param_count += 1

    gates = {
        "loc_within_budget": slim_eff_lines <= SLIM_LOC_BUDGET,
        "modules_within_budget": len(slim_files) <= SLIM_MAX_MODULES,
        "params_within_budget": slim_param_count <= SLIM_MAX_PARAMS,
    }
    return {
        "slim": {
            "module_count": len(slim_files),
            "module_budget": SLIM_MAX_MODULES,
            "total_lines": slim_total_lines,
            "effective_loc": slim_eff_lines,
            "loc_budget": SLIM_LOC_BUDGET,
            "param_count": slim_param_count,
            "param_budget": SLIM_MAX_PARAMS,
            "modules": module_stats,
        },
        "legacy_remaining": {
            "py_files": legacy_files,
            "py_lines": legacy_lines,
            "yaml_params": legacy_param_count,
        },
        "gates": gates,
        "all_gates_pass": all(gates.values()),
    }


def main() -> int:
    ws = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parents[2]
    report = audit_repo(ws)
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if report["all_gates_pass"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
