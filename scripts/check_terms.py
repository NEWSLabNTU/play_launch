#!/usr/bin/env python3
"""Phase 98 N5: fail when a retired word reaches user-facing text.

Phase 98 renamed contract vocabulary to the words the standards use
(rlm `docs/design/standard-names.md`): a hazard's `severity:` became
`integrity:`, a rung a degradation level, a ladder a fallback sequence, a
mode's `window:` a `min_dwell:`, a scope path an event chain, and eleven
rule ids moved. An old contract is refused naming the new key (N4); this
gate keeps the old words out of what a user READS: the guides, the README,
the messages the binaries print and the web UI.

What is scanned:

- Markdown: `README.md` and `docs/guide/**/*.md`, every line.
- Rust: the string literals of the product sources (diagnostics, help and
  log text), with format placeholders (`{rung}`) removed first, since a
  placeholder is an identifier and never printed. `#[cfg(test)]` modules
  are skipped: a test may spell an old word to prove it is refused.
- Rust `///` doc comments under `src/play_launch/src/cli/`, which clap
  prints as `--help`.
- JavaScript: the string and template literals of the web UI, `${...}`
  removed first.

History keeps the words of its time, so the roadmap, the design docs, the
issues, CLAUDE.md and the CHANGELOG are not scanned at all. A file that
must name an old word (one that maps it to the new one) goes in
`ALLOWED_FILES`; a single line may carry `terms: allow` in a comment.

It also fails on a run of eight or more spaces between two words of a
Rust string literal (#187): what a string continued onto the next source
line without a trailing `\` prints, the next line's indentation in the
middle of a sentence. A run after an escaped `\n` is indentation and is
allowed, as is one in a raw string, which spans lines with real newlines.

`--self-test` injects one old word into a copy of every scanned kind and
requires each to be reported, and does the same for a space run: a
negative control, run by `just check`.
"""

from __future__ import annotations

import argparse
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# (pattern, the word to use instead). Case-insensitive, whole words.
RETIRED: list[tuple[str, str]] = [
    (r"severity_levels", "`use:` of a profile"),
    (r"severity_scale", "integrity_scale"),
    (r"severity:\s*(?:ASIL|QM|SIL|DAL)", "integrity: <level>"),
    (r"\brungs?\b", "degradation level"),
    (r"\bladders?\b", "fallback sequence"),
    (r"\bscope[ -]paths?\b", "event chain"),
    (r"\bseverity-unknown\b", "integrity-unknown"),
    (r"\bseverity-scale-conflict\b", "integrity-scale-conflict"),
    (r"\bladder-rung-budget\b", "degradation-level-time"),
    (r"\bladder-unterminated\b", "fallback-without-mrc"),
    (r"\bladder-window-floor\b", "dwell-at-mrc"),
    (r"\bcall-unbounded-floor\b", "call-unbounded-mrc"),
    (r"\bwindow-expiry\b", "dwell-expiry"),
    (r"\bwindow-param\b", "dwell-param"),
    (r"\bwindow-unbound\b", "dwell-unbound"),
    (r"\bscope-budget\b", "chain-latency"),
    (r"\bscope-sampling-feasibility\b", "chain-sampling-feasibility"),
    # Phase 98 N6 M1: the platform file's key is `priority_assignment:`
    # (`mapper:` refused since rlm v0.3.9); a label naming the policy by
    # the old key (`Scheduling (posix, mapper=chain_aware)`) teaches it.
    (r"\bmapper=", "priority_assignment="),
    # Phase 98 N6, refused since rlm v0.3.9 (R+1, with model schema 4); the
    # words are listed here a release ahead of R+2, as in rlm's gate.
    (r"\bfault-reaction-budget\b", "fault-reaction-time"),
    (r"\bdegradation-level-budget\b", "degradation-level-time"),
    (r"\bbudget-overflow\b", "latency-bound-overflow"),
    (r"\bon_demand\b", "aperiodic"),
    (r"\bspontaneous\b", "aperiodic"),
    # Phase 99 T5 (rlm v0.3.12, R+2): the scheduling unit is a task. TIER
    # IV's packages (`tier4_*`, in every Autoware launch) and the company's
    # name ("TIER IV") are another word spelled the same; the pattern itself
    # leaves them out (no word boundary before a digit or `_`, a lookahead
    # for ` IV`), so no file is excluded for carrying them.
    (r"\btiers?\b(?![ \t]+IV\b)", "task"),
    # Phase 104 S3, refused since rlm v0.3.27 (R+1 and R+2 in one release).
    # `functions:` and `paths:` stay out: an rlx extension has a
    # `functions:` block and a node keeps its `paths:`.
    (r"\bintegrity_levels\b", "`use:` of a profile"),
    (r"\b(?:min_|max_)?rate_hz:", "`min_rate` / `max_rate` / `rate` with a unit"),
    (r"\bdrop_mps\b", "decrease"),
    (r"\bunsupervised_measured\b", "check --deny measured-unsupervised"),
    (r"(?<![\w-])enters-unknown-mode\b", "leaves-unknown-mode"),
    (r"(?<![\w-])enters-not-removed\b", "leaves-not-removed"),
    # Phase 107, refused since rlm v0.3.36 (R+1 and R+2 in one release);
    # the same list as rlm's gate.
    (r"\backnowledged:", "deviations:"),
    (r"\bon_violation\b", "fault_reaction"),
    (r"\bnot_sharing\b", "coupling_factors"),
    (r"\bstate:\s*true\b", "sampled: true"),
    (r"\bmax_count\b", "max + in"),
    (r"\btolerate:", "max + in"),
    (r"\bconsecutive:", "max_consecutive:"),
    (r"\bmin_dwell\b", "dwell: { min, max }"),
    (r"\brequires_lost\b", "requires: [{ lost: <c> }]"),
    (r"\bperiod_param\b", "period: $(param <name>) s"),
    (r"\bbudget_period:", "the platform file's reservations: { budget, period }"),
    (r"\back-(?:error|stale|renamed)\b", "deviation-error / -stale / -renamed"),
    (r"\bmode-(?:exit-target|exit-unwired|advance-unwired)\b", "transition-target / transition-unwired"),
]
# Markdown only: a mode's `window:` key in an example block.
MD_ONLY: list[tuple[str, str]] = [
    (r"^\s+window:", "dwell: { min }"),
    # Phase 98 N6 keys in an example block (refused since rlm v0.3.9).
    (r"^\s*-?\s*(?:guards|ingress|on_demand|mapper):", "monitors / arrival_curve / aperiodic / priority_assignment"),
]

COMPILED = [(re.compile(p, re.IGNORECASE), new) for p, new in RETIRED]
MD_COMPILED = COMPILED + [(re.compile(p), new) for p, new in MD_ONLY]

MARKDOWN_GLOBS = ["README.md", "docs/guide/**/*.md"]
RUST_DIRS = ["src/play_launch/src", "src/ros-launch-resolve/resolve/src"]
HELP_DIRS = ["src/play_launch/src/cli"]
JS_DIRS = ["src/play_launch/src/web/assets/js"]
JS_SKIP = ("vendor",)

# Files that name an old word to map it to the new one. Paths relative to
# the repository root.
ALLOWED_FILES: set[str] = set()

ALLOW_MARK = "terms: allow"


def rust_literals(text: str, with_kind: bool = False) -> list:
    """(1-based line of the literal's start, body) for each string literal,
    stopping at the first `#[cfg(test)]`; with `with_kind`, (line, body,
    is_raw)."""
    out: list = []
    i, n, line = 0, len(text), 1
    while i < n:
        c = text[i]
        if c == "\n":
            line += 1
            i += 1
        elif text.startswith("#[cfg(test)]", i):
            break
        elif text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            line += text.count("\n", i, j)
            i = j
        elif c == "r" and re.match(r'r#*"', text[i:]) and not (
            i > 0 and (text[i - 1].isalnum() or text[i - 1] == "_")
        ):
            hashes = re.match(r"r(#*)\"", text[i:]).group(1)
            start = i + 2 + len(hashes)
            end = text.find('"' + hashes, start)
            end = n if end < 0 else end
            out.append((line, text[start:end], True))
            line += text.count("\n", i, end)
            i = end + 1 + len(hashes)
        elif c == '"':
            j = i + 1
            while j < n and text[j] != '"':
                j += 2 if text[j] == "\\" else 1
            out.append((line, text[i + 1 : j], False))
            line += text.count("\n", i, j)
            i = j + 1
        elif c == "'":
            # A char literal ('a', '\n', '"') or a lifetime ('a).
            m = re.match(r"'(?:\\.|\\u\{[0-9a-fA-F]+\}|[^\\'])'", text[i:])
            i += len(m.group(0)) if m else 1
        else:
            i += 1
    return out if with_kind else [(k, b) for k, b, _ in out]


def strip_placeholders(body: str) -> str:
    # `{rung}`, `{}`, `{x:.2}`; `{{` is a literal brace.
    return re.sub(r"\{[A-Za-z0-9_.:?#<>+\-]*\}", "", body.replace("{{", "").replace("}}", ""))


def js_literals(text: str) -> list[tuple[int, str]]:
    out: list[tuple[int, str]] = []
    for m in re.finditer(r"`(?:\\.|[^`\\])*`|'(?:\\.|[^'\\\n])*'|\"(?:\\.|[^\"\\\n])*\"", text):
        line = text.count("\n", 0, m.start()) + 1
        inner = m.group(0)[1:-1]
        if m.group(0).startswith("`"):
            # An expression inside a template (htm's `title=${'...'}`) holds
            # literals of its own; scan them, not the expression's names.
            for e in re.finditer(r"\$\{([^}]*)\}", inner):
                for k, b in js_literals(e.group(1)):
                    out.append((line + inner.count("\n", 0, e.start()) + k - 1, b))
            inner = re.sub(r"\$\{[^}]*\}", "", inner)
        out.append((line, inner))
    return out


def line_allowed(lines: list[str], lineno: int) -> bool:
    """The line carries the mark, or the line is in a `///` block whose
    first line follows a plain `//` comment carrying it (a `///` line
    cannot carry it: clap would print it)."""
    if not 0 < lineno <= len(lines):
        return False
    if ALLOW_MARK in lines[lineno - 1]:
        return True
    k = lineno - 1
    if not lines[k].strip().startswith("///"):
        return False
    while k > 0 and lines[k - 1].strip().startswith("///"):
        k -= 1
    prev = lines[k - 1].strip() if k > 0 else ""
    return prev.startswith("//") and not prev.startswith("///") and ALLOW_MARK in prev


def scan_body(rel: str, lines: list[str], start: int, body: str, patterns, hits: list[str]) -> None:
    for pat, new in patterns:
        for m in pat.finditer(body):
            lineno = start + body.count("\n", 0, m.start())
            if line_allowed(lines, lineno):
                continue
            hits.append(f"{rel}:{lineno}: retired word '{m.group(0).strip()}' -- write {new}")


# Eight, not three: aligned columns and `#   run:   {}` headers use runs
# of three to six on purpose, and every continuation found so far printed
# fourteen or more (a continuation line's indentation).
SPACE_RUN = re.compile(r"(\S)( {8,})(?=\S)")


def space_runs(rel: str, lines: list[str], start: int, body: str, hits: list[str]) -> None:
    """A run of 8+ spaces between two non-blank characters of a literal,
    unless it follows an escaped newline (`\\n   indented`)."""
    for m in SPACE_RUN.finditer(body):
        if body[m.start() - 1 : m.start() + 1] == "\\n":
            continue
        lineno = start + body.count("\n", 0, m.start())
        if line_allowed(lines, lineno):
            continue
        hits.append(
            f"{rel}:{lineno}: {len(m.group(2))} spaces in the middle of a string literal "
            "-- a string continued onto the next line needs a trailing `\\`"
        )


def scan(root: Path) -> list[str]:
    hits: list[str] = []

    def rel(p: Path) -> str:
        return p.relative_to(root).as_posix()

    for glob in MARKDOWN_GLOBS:
        for p in sorted(root.glob(glob)):
            if rel(p) in ALLOWED_FILES:
                continue
            lines = p.read_text().splitlines()
            for k, text_line in enumerate(lines, 1):
                scan_body(rel(p), lines, k, text_line, MD_COMPILED, hits)

    for d in RUST_DIRS:
        for p in sorted((root / d).rglob("*.rs")):
            if rel(p) in ALLOWED_FILES or "/tests/" in rel(p):
                continue
            text = p.read_text()
            lines = text.splitlines()
            for start, body, raw in rust_literals(text, with_kind=True):
                scan_body(rel(p), lines, start, strip_placeholders(body), COMPILED, hits)
                if not raw:
                    space_runs(rel(p), lines, start, body, hits)

    for d in HELP_DIRS:
        for p in sorted((root / d).rglob("*.rs")):
            if rel(p) in ALLOWED_FILES:
                continue
            lines = p.read_text().splitlines()
            for k, text_line in enumerate(lines, 1):
                s = text_line.strip()
                if s.startswith("///"):
                    scan_body(rel(p), lines, k, s[3:], COMPILED, hits)

    for d in JS_DIRS:
        for p in sorted((root / d).rglob("*.js")):
            if rel(p) in ALLOWED_FILES or any(s in p.parts for s in JS_SKIP):
                continue
            text = p.read_text()
            lines = text.splitlines()
            for start, body in js_literals(text):
                scan_body(rel(p), lines, start, body, COMPILED, hits)

    # A literal spanning lines reports each match once.
    return sorted(set(hits))


def self_test() -> int:
    """Inject one old word per scanned kind; every one must be reported,
    and each kind's clean twin must not be."""
    cases = {
        "docs/guide/x.md": ("Each rung is a mode.\n", "Each degradation level is a mode.\n"),
        "README.md": ("modes:\n  stop:\n    window: 10s\n", "modes:\n  stop:\n    dwell: { min: 10s }\n"),
        "src/play_launch/src/a.rs": (
            'fn f(rung: &str) { eprintln!("hazard {rung}: scope-budget over"); }\n',
            'fn f(rung: &str) { eprintln!("hazard {rung}: chain-latency over"); }\n',
        ),
        "src/ros-launch-resolve/resolve/src/e.rs": (
            'fn f(t: &str, m: &str) { eprintln!("Scheduling ({t}, mapper={m})"); }\n',
            'fn f(t: &str, m: &str) { eprintln!("Scheduling ({t}, priority_assignment={m})"); }\n',
        ),
        "docs/guide/y.md": ("hazards:\n  h:\n    guards: [a]\n", "hazards:\n  h:\n    monitors: [a]\n"),
        "src/play_launch/src/f.rs": (
            'const M: &str = "acknowledge fault-reaction-budget";\n',
            'const M: &str = "acknowledge fault-reaction-time";\n',
        ),
        "src/ros-launch-resolve/resolve/src/b.rs": (
            'const M: &str = r#"the ladder ends"#;\n',
            'const M: &str = r#"the fallback sequence ends"#; // a ladder in a comment\n',
        ),
        "src/play_launch/src/g.rs": (
            'const M: &str = "applied tier {name}";\n',
            'const M: &str = "applied task {name}";\n',
        ),
        "docs/guide/t.md": ("A tier is a scheduling unit.\n", "A task is a scheduling unit.\n"),
        # TIER IV's packages and name: never a hit.
        "docs/guide/t4.md": (
            "Each tier is applied.\n",
            "`ros2 launch tier4_system_launch system.launch.xml` (TIER IV's tier4_* packages).\n",
        ),
        # Phase 107 (refused since rlm v0.3.36).
        "docs/guide/p107.md": (
            "contract:\n  acknowledged:\n    - { rule: r }\n",
            "contract:\n  deviations:\n    - { rule: r }\n",
        ),
        "src/play_launch/src/h.rs": (
            'const M: &str = "a missed state: true tag";\n',
            'const M: &str = "a missed sampled: true";\n',
        ),
        # A `//` mark on the line above a `--help` line allows that line.
        "src/play_launch/src/cli/m.rs": (
            "/// Rewrites `on_violation:`.\nstruct A;\n",
            "// terms: allow\n/// Rewrites\n/// `on_violation:`.\nstruct A;\n",
        ),
        "src/play_launch/src/cli/c.rs": ("/// Print each scope path.\nstruct A;\n", "/// Print each event chain.\nstruct A;\n"),
        # #187: a string continued without `\` prints the indentation.
        "src/play_launch/src/sp.rs": (
            'const M: &str = "a timeout of {:.2} ms and                      backoff";\n',
            'const M: &str = "a timeout of {:.2} ms and \\\n                 backoff";\n'
            'const N: &str = "nodes:\\n  a:\\n    params: x";\n'
            'const R: &str = r#"a:\n    b: 1"#;\n',
        ),
        "src/play_launch/src/web/assets/js/d.js": (
            "const t = html`<div title=${'Contract scope path ' + name}>x</div>`;\n",
            "const t = `Contract event chain ${name}`; const rung = 1;\n",
        ),
    }
    failed = 0
    for path, (bad, good) in cases.items():
        for body, want in ((bad, True), (good, False)):
            with tempfile.TemporaryDirectory(dir=ROOT / "tmp") as td:
                p = Path(td) / path
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(body)
                got = any(h.startswith(path + ":") for h in scan(Path(td)))
                if got != want:
                    failed += 1
                    print(f"check-terms self-test: {path}: {'missed' if want else 'false hit on'} {body!r}", file=sys.stderr)
    # A test module may spell an old word.
    with tempfile.TemporaryDirectory(dir=ROOT / "tmp") as td:
        p = Path(td) / "src/play_launch/src/e.rs"
        p.parent.mkdir(parents=True)
        p.write_text('#[cfg(test)]\nmod tests { const X: &str = "rung"; }\n')
        if scan(Path(td)):
            failed += 1
            print("check-terms self-test: a #[cfg(test)] module was scanned", file=sys.stderr)
    if failed:
        return 1
    print("check-terms self-test: every injected word and space run reported, no false hit")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--self-test", action="store_true")
    a = ap.parse_args()
    (ROOT / "tmp").mkdir(exist_ok=True)
    if a.self_test:
        return self_test()
    hits = scan(ROOT)
    for h in hits:
        print(h)
    if hits:
        print(
            f"check-terms: {len(hits)} retired word(s) or space run(s) in user-facing text (phases 98-107, #187)",
            file=sys.stderr,
        )
        return 1
    print("check-terms: no retired word in user-facing text")
    return 0


if __name__ == "__main__":
    sys.exit(main())
