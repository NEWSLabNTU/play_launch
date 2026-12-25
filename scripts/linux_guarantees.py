#!/usr/bin/env python3
"""Check play_launch's guarantees ledger and generate the guide page from it.

`docs/design/linux-guarantees.toml` says how far each property of rlm's
shared ledger holds on Linux, plus the host properties (H<n>) only this side
has. It is read together with rlm's `docs/design/guarantees.toml` at the tag
this repository PINS, so a bump that adds a property, or changes what rlm
claims for play_launch, fails here until the Linux cell has been read again.

Refused:
  - a P id rlm does not have, or one of rlm's missing here;
  - a P title or `lean` cell written here (rlm's is used);
  - done or partial with no evidence, written or merged from rlm; planned or
    n/a with any, which includes rlm citing play_launch for that cell;
  - partial without a note;
  - a verdict contradicting rlm's `done` without `disputes_rlm`, a `done`
    where rlm has less, or a `disputes_rlm` that no longer disputes;
  - evidence that names nothing in this tree;
  - an `issues` entry that is not an open GitHub issue of this repository
    (read with `gh`; where `gh` cannot answer, that one check is skipped and
    says so).

usage: linux_guarantees.py            write docs/guide/guarantees.md
       linux_guarantees.py --check    check the ledger and that the page is current
       linux_guarantees.py --self-test
"""

from __future__ import annotations

import copy
import re
import sys
from pathlib import Path

import check_guarantees as cg

REPO = cg.REPO
LEDGER = REPO / "docs/design/linux-guarantees.toml"
PAGE = REPO / "docs/guide/guarantees.md"
HEALTH_DIR = REPO / "src/play_launch/src/health"

COLUMNS = [
    ("lean", "Proved"),
    ("static", "Checked before it runs"),
    ("runtime", "Enforced while it runs"),
    ("monitor", "Monitored while it runs"),
]
WORD = {"done": "yes", "partial": "partly", "planned": "not yet", "n/a": "n/a"}
KIND = {
    "rule": "check",
    "monitor-key": "monitor",
    "health": "Health page",
    "symbol": "code",
    "test": "test",
    "lean-decl": "theorem",
}


REPO_SLUG = "nano-ros-project/play_launch"


def open_issues() -> set[int] | None:
    """Open GitHub issues, or None where nothing can say (offline, no login).

    `gh` where it is signed in; else GitHub's REST API with `GH_TOKEN` or
    `GITHUB_TOKEN`, which is how CI's `check` job reads them (its image has
    no `gh`, and the workflow token with `issues: read` is enough, #286).
    """
    import json
    import os
    import subprocess

    try:
        out = subprocess.run(
            ["gh", "issue", "list", "-R", REPO_SLUG, "--state", "open", "--limit", "1000",
             "--json", "number"],
            capture_output=True, text=True, timeout=60, check=True,
        ).stdout
        return {i["number"] for i in json.loads(out)}
    except (OSError, subprocess.SubprocessError):
        pass
    token = os.environ.get("GH_TOKEN") or os.environ.get("GITHUB_TOKEN")
    if not token:
        return None
    import urllib.error
    import urllib.request

    found: set[int] = set()
    for page in range(1, 21):
        req = urllib.request.Request(
            f"https://api.github.com/repos/{REPO_SLUG}/issues"
            f"?state=open&per_page=100&page={page}",
            headers={
                "Authorization": f"Bearer {token}",
                "Accept": "application/vnd.github+json",
                "User-Agent": "linux-guarantees-check",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=60) as r:
                items = json.load(r)
        except (OSError, urllib.error.URLError, ValueError):
            return None
        # The issues endpoint lists pull requests too.
        found |= {i["number"] for i in items if "pull_request" not in i}
        if len(items) < 100:
            return found
    return None


def resolve(entry: dict, files: dict[Path, str], tests: set[str]) -> str | None:
    """None when `entry` names something in this tree, else the problem."""
    kind, ref = entry["kind"], entry["ref"]
    if kind in ("rule", "symbol"):
        return cg.resolve(entry, files)
    if kind in ("monitor-key", "health"):
        home = cg.MONITOR_DIR if kind == "monitor-key" else HEALTH_DIR
        found = any(f'"{ref}"' in t for p, t in files.items() if home in p.parents)
        return None if found else f'no source under {home.relative_to(REPO)} spells "{ref}"'
    if kind == "test":
        return None if ref in tests else "no test function has this name"
    return f"unknown kind {kind!r}"


def merge(ledger: dict, rlm: dict) -> list[dict]:
    """The rows of the page: our verdicts, rlm's titles, lean and evidence."""
    shared = {p["id"]: p for p in rlm["property"]}
    rows = []
    for prop in copy.deepcopy(ledger["property"]):
        theirs = shared.get(prop["id"])
        if theirs:
            prop["title"] = theirs["title"]
            prop["lean"] = theirs["lean"]
        for col in ("static", "runtime", "monitor"):
            cell = prop.get(col)
            if cell is None:
                continue
            own = [{"repo": "play_launch", **e} for e in cell.get("evidence", [])]
            inherited = [
                e
                for e in (theirs or {}).get(col, {}).get("evidence", [])
                # rlm's own rules count for us only where we claim something:
                # play_launch runs them, but may judge the property uncovered.
                if e["repo"] == "play_launch"
                or (e["repo"] == "rlm" and cell.get("status") in ("done", "partial"))
            ]
            seen, merged = set(), []
            for e in inherited + own:
                key = (e["repo"], e["kind"], e["ref"])
                if key not in seen:
                    seen.add(key)
                    merged.append(e)
            cell["evidence"] = merged
        rows.append(prop)
    return rows


def check(ledger: dict, rlm: dict, files, tests: set[str], issues: set[int] | None) -> list[str]:
    errs = []
    shared = {p["id"]: p for p in rlm["property"]}
    ids = [p["id"] for p in ledger["property"]]
    errs += [f"{i}: listed twice" for i in sorted({i for i in ids if ids.count(i) > 1})]
    errs += [f"{i}: in ros-contract's ledger and not here" for i in shared if i not in ids]
    for prop in ledger["property"]:
        pid = prop["id"]
        if pid in shared:
            errs += [f"{pid}: `{k}` is ros-contract's, do not write it here" for k in ("title", "lean") if k in prop]
        elif not re.fullmatch(r"H\d+", pid):
            errs.append(f"{pid}: ros-contract has no such property, and a host property is H<n>")
        else:
            errs += [f"{pid}: `{k}` is missing" for k in ("title", "lean") if k not in prop]
    for prop in merge(ledger, rlm):
        pid = prop["id"]
        for col in ("static", "runtime", "monitor"):
            at = f"{pid}.{col}"
            cell = prop.get(col)
            if cell is None:
                errs.append(f"{at}: missing")
                continue
            status = cell.get("status")
            unknown = set(cell) - {"status", "note", "evidence", "issues", "disputes_rlm"}
            errs += [f"{at}: unknown key `{k}`" for k in sorted(unknown)]
            if status not in WORD:
                errs.append(f"{at}: unknown status {status!r}")
                continue
            if status in ("done", "partial") and not cell["evidence"]:
                errs.append(f"{at}: {status} with no evidence")
            if status in ("planned", "n/a") and cell["evidence"]:
                refs = ", ".join(e["ref"] for e in cell["evidence"])
                errs.append(f"{at}: {status}, yet it has evidence ({refs})")
            if status == "partial" and not cell.get("note"):
                errs.append(f"{at}: partial without a note saying what is missing")
            for e in cell["evidence"]:
                if e["repo"] == "play_launch" and (why := resolve(e, files, tests)):
                    errs.append(f"{at} {e['kind']}:{e['ref']}: {why}")
            for n in cell.get("issues", []):
                if issues is not None and n not in issues:
                    errs.append(f"{at}: issue #{n} is not open on GitHub; read the cell again")
            theirs = shared.get(pid, {}).get(col, {}).get("status")
            disputed = theirs == "done" and status != "done"
            if disputed and "disputes_rlm" not in cell:
                errs.append(f"{at}: ros-contract says done and this says {status}; add `disputes_rlm` or fix it")
            if not disputed and "disputes_rlm" in cell:
                errs.append(f"{at}: `disputes_rlm`, but ros-contract no longer says done")
            if theirs in ("planned", "partial") and status == "done":
                errs.append(f"{at}: done here, only {theirs} in ros-contract's ledger")
            if theirs is not None and (theirs == "n/a") != (status == "n/a"):
                errs.append(f"{at}: {status} here, {theirs} in ros-contract's ledger")
    return errs


def render(rows: list[dict], tag: str) -> str:
    out = [
        "# What play_launch guarantees on Linux",
        "",
        "<!-- GENERATED by scripts/linux_guarantees.py from docs/design/linux-guarantees.toml",
        f"     and ros-launch-manifest {tag}'s docs/design/guarantees.toml. Do not edit.",
        "     Regenerate: just gen-guarantees. Gated by: just check-guarantees -->",
        "",
        "A contract states bounds: how late a message may arrive, how long an input",
        "may be silent, how fast a fault must be answered. This page says, property",
        "by property, what stands behind those bounds when the system runs on Linux",
        "under play_launch:",
        "",
        "- **Proved**: a machine-checked proof that the analysis is right for every",
        "  system it accepts. The proofs are shared with nano-ros.",
        "- **Checked before it runs**: `play_launch check` analyses the system and",
        "  reports a bound it cannot meet.",
        "- **Enforced while it runs**: a violation is prevented or contained.",
        "- **Monitored while it runs**: a violation is detected and reported.",
        "",
        "\"Partly\" means some of the property is covered; the notes say which part is",
        "missing. The monitors need interception, which is on when a contract is found",
        "(see [Runtime contract enforcement](runtime-enforcement.md)).",
    ]
    groups = [
        (
            "Contract properties",
            "These are shared with nano-ros, whose own status on a microcontroller can differ.",
            [r for r in rows if not r["id"].startswith("H")],
        ),
        (
            "Host properties",
            "These are Linux mechanisms with no counterpart on a microcontroller.",
            [r for r in rows if r["id"].startswith("H")],
        ),
    ]
    for title, intro, members in groups:
        out += [
            "",
            f"## {title}",
            "",
            intro,
            "",
            "| | Property | " + " | ".join(label for _, label in COLUMNS) + " |",
            "|---|---|" + "---|" * len(COLUMNS),
        ]
        for r in members:
            cells = " | ".join(WORD[r[c]["status"]] for c, _ in COLUMNS)
            out.append(f"| [{r['id']}](#{r['id'].lower()}) | {r['title']} | {cells} |")
    out += ["", "## Notes and evidence"]
    for r in rows:
        out += ["", f"### {r['id']}", "", f"{r['title']}.", ""]
        lines = []
        for col, label in COLUMNS:
            cell = r[col]
            evidence = cell.get("evidence", [])
            if not (evidence or cell.get("note") or cell.get("issues")):
                continue
            line = f"- **{label}: {WORD[cell['status']]}.**"
            if cell.get("note"):
                line += f" {cell['note']}"
            lines.append(line)
            if evidence:
                refs = ", ".join(f"`{e['ref']}` ({KIND[e['kind']]})" for e in evidence)
                lines.append(f"  Evidence: {refs}.")
            if cell.get("issues"):
                links = ", ".join(issue_link(n) for n in cell["issues"])
                lines.append(f"  Open: {links}.")
        out += lines or ["Nothing covers this on Linux yet."]
    return "\n".join(out) + "\n"


def issue_link(n: int) -> str:
    return f"[#{n}](https://github.com/{REPO_SLUG}/issues/{n})"


def pinned_tag() -> str:
    text = (REPO / "tests/Cargo.toml").read_text()
    m = re.search(r'ros-launch-manifest[\w-]*\s*=\s*\{[^}]*tag\s*=\s*"([^"]+)"', text)
    if m:
        return m.group(1)
    # A commit pin, as a bump prepared before its tag carries.
    m = re.search(r'ros-launch-manifest[\w-]*\s*=\s*\{[^}]*rev\s*=\s*"([0-9a-f]+)"', text)
    if m:
        return m.group(1)[:7]
    raise SystemExit("linux_guarantees: no ros-launch-manifest tag or rev in tests/Cargo.toml")


def self_test(files, tests: set[str]) -> None:
    """Each refusal must be able to fire, or a pass means nothing."""
    rlm = cg.tomllib.loads("""
[[property]]
id = "P1"
title = "One"
lean = { status = "planned" }
static = { status = "done", evidence = [{ repo = "play_launch", kind = "rule", ref = "chain-latency" }] }
runtime = { status = "planned" }
monitor = { status = "n/a" }
""")
    good = cg.tomllib.loads("""
[[property]]
id = "P1"
static = { status = "done" }
runtime = { status = "partial", note = "half", evidence = [{ kind = "health", ref = "crash_loop" }], issues = [7] }
monitor = { status = "n/a" }
[[property]]
id = "H1"
title = "Host"
lean = { status = "n/a" }
static = { status = "planned" }
runtime = { status = "planned" }
monitor = { status = "partial", note = "x", evidence = [{ kind = "monitor-key", ref = "hazard-detected" }, { kind = "test", ref = "rlm_trace_conformance" }] }
""")
    run = lambda led, iss=frozenset({7}): check(led, rlm, files, tests, set(iss))
    assert run(good) == [], run(good)

    def broken(path: list, value, want: str) -> None:
        led = copy.deepcopy(good)
        at = led["property"]
        for k in path[:-1]:
            at = at[k]
        if value is None:
            del at[path[-1]]
        else:
            at[path[-1]] = value
        got = run(led)
        assert any(want in e for e in got), f"self-test: {path}={value!r} gave {got}, wanted {want!r}"

    broken([0, "id"], "P9", "in ros-contract's ledger and not here")
    broken([0, "id"], "P9", "ros-contract has no such property")
    broken([0, "title"], "mine", "is ros-contract's")
    broken([0, "static", "status"], "planned", "yet it has evidence")
    broken([0, "static"], {"status": "partial", "note": "x"}, "add `disputes_rlm`")
    broken([0, "static", "disputes_rlm"], "x", "no longer says done")
    broken([0, "runtime", "status"], "done", "only planned in ros-contract")
    broken([0, "runtime", "status"], "n/a", "n/a here")
    broken([0, "runtime", "note"], None, "without a note")
    broken([0, "runtime", "evidence"], [], "with no evidence")
    broken([0, "runtime", "typo"], 1, "unknown key")
    broken([0, "runtime"], None, "missing")
    broken([1, "monitor", "evidence", 0, "ref"], "hazard-detecte", "spells")
    broken([1, "monitor", "evidence", 1, "ref"], "no_such_test", "no test function")
    assert any("not open" in e for e in run(good, ())), "self-test: a closed issue must fail"


def main() -> int:
    files = cg.sources()
    tests = set(cg.test_names())
    self_test(files, tests)
    if "--self-test" in sys.argv:
        print("linux_guarantees: self-test OK")
        return 0
    source = cg.pinned_ledger()
    ledger = cg.tomllib.loads(LEDGER.read_text())
    rlm = cg.tomllib.loads(source.read_text())
    issues = open_issues()
    if issues is None:
        print("linux_guarantees: NOT CHECKED that each cell's issues are open (neither `gh` nor a "
              "GH_TOKEN/GITHUB_TOKEN could list them)")
    errs = check(ledger, rlm, files, tests, issues)
    if errs:
        print(f"linux_guarantees: {len(errs)} problem(s) in {LEDGER.relative_to(REPO)}, read against {source}:")
        for e in errs:
            print(f"  {e}")
        return 1
    rows = merge(ledger, rlm)
    page = render(rows, pinned_tag())
    where = PAGE.relative_to(REPO)
    if "--check" not in sys.argv:
        PAGE.write_text(page)
        print(f"linux_guarantees: wrote {where}")
    elif not PAGE.is_file() or PAGE.read_text() != page:
        print(f"linux_guarantees: {where} is stale. Regenerate it with `just gen-guarantees` and commit it.")
        return 1
    n = sum(len(r[c].get("evidence", [])) for r in rows for c, _ in COLUMNS)
    print(f"linux_guarantees: OK, {len(rows)} properties, {n} evidence entries, ros-contract {pinned_tag()}")
    for r in rows:
        for col, _ in COLUMNS:
            if why := r[col].get("disputes_rlm"):
                print(f"  differs from ros-contract at {r['id']}.{col}: {why}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
