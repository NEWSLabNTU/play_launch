#!/usr/bin/env python3
"""Resolve play_launch's pointers in rlm's guarantees ledger.

rlm's `docs/design/guarantees.toml` says, per proof-plan property, what
proves, checks, enforces and monitors it, with evidence pointers into rlm,
play_launch and nano-ros. rlm resolves its own pointers; each consumer
resolves the ones naming it, against the ledger of the tag it PINS, so a
cell can only claim what this tree has. The ledger is read from cargo's
checkout of the pinned tag (found through `cargo metadata` in tests/), so it
moves only when `just bump-manifest` does, and nothing is fetched.

Grammar (the ledger's header, agreed between rlm, play_launch and nano-ros):
  rule         the rule id as a quoted string literal in non-test Rust
  monitor-key  the same, under src/play_launch/src/runtime_enforcement/, and
               a run-time id (ending -runtime or -unverified)
  symbol       a Rust path qualified until it names one definition:
               `module::item` or `Type::method`
  test         a test function's bare name (rlm v0.3.64)
  lean-decl    rlm only; refused here

Non-test means: files outside a `tests/` directory, with every
`#[cfg(test)] mod name { ... }` block removed by counting braces. A file is
never cut at its first `#[cfg(test)]`, which may mark a single item.

usage: check_guarantees.py [--ledger PATH] [--self-test]
exit 0 when every play_launch pointer resolves, 1 otherwise.
"""

from __future__ import annotations

import functools
import json
import re
import subprocess
import sys
from pathlib import Path

try:
    import tomllib  # Python 3.11+
except ModuleNotFoundError:  # pragma: no cover - Humble's Python 3.10
    import tomli as tomllib

REPO = Path(__file__).resolve().parent.parent
SOURCES = [
    REPO / "src/play_launch/src",
    REPO / "src/ros-launch-resolve",
    REPO / "src/play_launch_interception/src",
    REPO / "src/play_launch_e2e/src",
]
MONITOR_DIR = REPO / "src/play_launch/src/runtime_enforcement"
ITEM = re.compile(
    r"^\s*(?:pub(?:\([^)]*\))?\s+)?(?:unsafe\s+|async\s+|const\s+|extern\s+\"C\"\s+)*"
    r"(fn|struct|enum|trait|mod|type|const|static)\s+([A-Za-z_][A-Za-z0-9_]*)",
    re.M,
)
IMPL = re.compile(r"^\s*impl(?:<[^>]*>)?\s+(?:[A-Za-z_:<>, ]+\s+for\s+)?([A-Za-z_][A-Za-z0-9_]*)", re.M)


def strip_test_modules(text: str) -> str:
    """Drop every `#[cfg(test)] mod name { ... }` block, braces counted."""
    out, i = [], 0
    pat = re.compile(r"#\[cfg\(test\)\]\s*(?:pub\s+)?mod\s+\w+\s*\{")
    while True:
        m = pat.search(text, i)
        if not m:
            out.append(text[i:])
            return "".join(out)
        out.append(text[i : m.start()])
        depth, j = 1, m.end()
        while j < len(text) and depth:
            c = text[j]
            if c == "{":
                depth += 1
            elif c == "}":
                depth -= 1
            j += 1
        i = j


def sources() -> dict[Path, str]:
    files = {}
    for root in SOURCES:
        for p in root.rglob("*.rs"):
            if "tests" in p.relative_to(REPO).parts or "target" in p.parts:
                continue
            files[p] = strip_test_modules(p.read_text(errors="replace"))
    return files


def impl_blocks(text: str):
    """(type name, body) for each `impl` block."""
    for m in IMPL.finditer(text):
        open_at = text.find("{", m.end())
        if open_at < 0:
            continue
        depth, j = 1, open_at + 1
        while j < len(text) and depth:
            depth += {"{": 1, "}": -1}.get(text[j], 0)
            j += 1
        yield m.group(1), text[open_at:j]


def resolve_symbol(ref: str, files: dict[Path, str]) -> str | None:
    """None when `ref` names exactly one definition, else the problem."""
    parts = ref.split("::")
    name, quals = parts[-1], parts[:-1]
    hits = []
    for path, text in files.items():
        rel = str(path.relative_to(REPO))
        for m in ITEM.finditer(text):
            if m.group(2) != name:
                continue
            if all(q in rel.replace("/", "::").replace(".rs", "") for q in quals):
                hits.append(f"{rel} ({m.group(1)})")
        if quals:
            for ty, body in impl_blocks(text):
                if ty == quals[-1] and re.search(rf"\bfn\s+{re.escape(name)}\b", body):
                    hits.append(f"{rel} (impl {ty})")
    hits = sorted(set(hits))
    if not hits:
        return "no definition found"
    if len(hits) > 1:
        return "ambiguous, qualify it: " + ", ".join(hits)
    return None


TEST_FN = re.compile(r"#\[(?:tokio::)?test[^\]]*\]\s*(?:#\[[^\]]*\]\s*)*(?:async\s+)?fn\s+(\w+)")


@functools.cache
def test_names() -> frozenset[str]:
    """Every test function in this tree, unit and integration."""
    return frozenset(
        name
        for root in (*SOURCES, REPO / "tests")
        for p in root.rglob("*.rs")
        if "target" not in p.parts
        for name in TEST_FN.findall(p.read_text(errors="replace"))
    )


def resolve(entry: dict, files: dict[Path, str]) -> str | None:
    kind, ref = entry["kind"], entry["ref"]
    literal = f'"{ref}"'
    if kind == "rule":
        return None if any(literal in t for t in files.values()) else f"no non-test source spells {literal}"
    if kind == "monitor-key":
        if not (ref.endswith("-runtime") or ref.endswith("-unverified")):
            return "a monitor key ends in -runtime or -unverified"
        found = any(literal in t for p, t in files.items() if MONITOR_DIR in p.parents)
        return None if found else f"no run-time monitor emits {literal}"
    if kind == "symbol":
        return resolve_symbol(ref, files)
    if kind == "lean-decl":
        return "play_launch has no Lean declarations"
    if kind == "test":
        return None if ref in test_names() else "no test function has this name"
    return f"unknown kind {kind!r}"


def pointers(ledger: dict):
    for prop in ledger.get("property", []):
        for column in ("lean", "static", "runtime", "monitor"):
            for e in prop.get(column, {}).get("evidence", []):
                if e.get("repo") == "play_launch":
                    yield prop["id"], column, e


def pinned_ledger() -> Path:
    out = subprocess.run(
        ["cargo", "metadata", "--format-version", "1"],
        cwd=REPO / "tests",
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    for pkg in json.loads(out)["packages"]:
        if pkg["name"] == "ros-launch-manifest-types":
            root = Path(pkg["manifest_path"]).parent.parent
            return root / "docs/design/guarantees.toml"
    raise SystemExit("check_guarantees: ros-launch-manifest-types is not in tests/'s dependency graph")


def check(ledger: dict, files: dict[Path, str]) -> list[str]:
    return [
        f"{pid}.{col} {e['kind']}:{e['ref']}: {why}"
        for pid, col, e in pointers(ledger)
        if (why := resolve(e, files)) is not None
    ]


def self_test(files: dict[Path, str]) -> None:
    """Each kind must be able to fail, or a pass means nothing."""
    good = [
        {"repo": "play_launch", "kind": "rule", "ref": "fault-reaction-time"},
        {"repo": "play_launch", "kind": "monitor-key", "ref": "outage-runtime"},
        {"repo": "play_launch", "kind": "symbol", "ref": "fault::Plan"},
        {"repo": "play_launch", "kind": "test", "ref": "rlm_trace_conformance"},
    ]
    bad = [
        {"repo": "play_launch", "kind": "rule", "ref": "fault-reaction-tim"},
        {"repo": "play_launch", "kind": "monitor-key", "ref": "fault-reaction-time"},
        {"repo": "play_launch", "kind": "monitor-key", "ref": "no-such-runtime"},
        {"repo": "play_launch", "kind": "symbol", "ref": "no_such_item"},
        {"repo": "play_launch", "kind": "symbol", "ref": "new"},
        {"repo": "play_launch", "kind": "lean-decl", "ref": "Rlm.thing"},
        {"repo": "play_launch", "kind": "test", "ref": "no_such_test"},
    ]
    for e in good:
        assert resolve(e, files) is None, f"self-test: {e} should resolve: {resolve(e, files)}"
    for e in bad:
        assert resolve(e, files) is not None, f"self-test: {e} should not resolve"
    stripped = strip_test_modules('a\n#[cfg(test)]\nfn one() {}\nb\n#[cfg(test)]\nmod t { fn x() { "z" } }\nc')
    assert "fn one" in stripped and '"z"' not in stripped and stripped.endswith("c"), stripped


def main() -> int:
    args = sys.argv[1:]
    files = sources()
    self_test(files)
    if "--self-test" in args:
        print(f"check_guarantees: self-test OK ({len(files)} non-test sources)")
        return 0
    path = Path(args[args.index("--ledger") + 1]) if "--ledger" in args else pinned_ledger()
    if not path.is_file():
        print(f"check_guarantees: the pinned ros-contract has no ledger ({path}); nothing to check")
        return 0
    ledger = tomllib.loads(path.read_text())
    problems = check(ledger, files)
    n = sum(1 for _ in pointers(ledger))
    if problems:
        print(f"check_guarantees: {len(problems)} of {n} play_launch pointer(s) do not resolve ({path}):")
        for p in problems:
            print(f"  {p}")
        return 1
    print(f"check_guarantees: all {n} play_launch pointer(s) resolve ({path})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
