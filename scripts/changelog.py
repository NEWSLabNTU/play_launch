#!/usr/bin/env python3
"""Changelog fragments.

A pull request does not edit CHANGELOG.md: it adds one file under
changelog.d/, named <issue-or-pr>-<slug>.md, holding its entry as it will
read in the changelog (a list item starting "- **Fixed:**", "- **Added:**"
or "- **Changed:**"). Every PR used to add its entry at the top of
"## Unreleased", so any two open PRs conflicted there.

  changelog.py fold    fold every fragment into "## Unreleased", in file
                       name order, and delete the fragments (`just changelog`,
                       run when a release is cut)
  changelog.py check   fail when this branch adds lines to "## Unreleased"
                       without folding fragments (`just check-changelog`)
"""

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CHANGELOG = ROOT / "CHANGELOG.md"
FRAGMENTS = ROOT / "changelog.d"
HEADING = "## Unreleased\n"
PREFIX = re.compile(r"^- \*\*(Fixed|Added|Changed|Removed|Deprecated|Security):\*\*")


def fragments() -> list[Path]:
    return sorted(p for p in FRAGMENTS.glob("*.md") if p.name != "README.md")


def unreleased(text: str) -> str:
    """The body of "## Unreleased", up to the next version heading."""
    start = text.index(HEADING) + len(HEADING)
    end = text.find("\n## ", start)
    return text[start : end if end >= 0 else len(text)]


def fold() -> int:
    frags = fragments()
    if not frags:
        print("changelog: no fragments to fold")
        return 0
    bad = [p.name for p in frags if not PREFIX.match(p.read_text())]
    if bad:
        print(f"changelog: not an entry (start with '- **Fixed:**' etc.): {', '.join(bad)}")
        return 1
    text = CHANGELOG.read_text()
    at = text.index(HEADING) + len(HEADING)
    entries = "".join(p.read_text().strip("\n") + "\n" for p in frags)
    rest = text[at:].lstrip("\n")
    CHANGELOG.write_text(text[:at] + "\n" + entries + ("\n" if rest.startswith("## ") else "") + rest)
    for p in frags:
        p.unlink()
    print(f"changelog: folded {len(frags)} fragment(s) into Unreleased")
    return 0


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=True).stdout


def check() -> int:
    bad = [p.name for p in fragments() if not PREFIX.match(p.read_text())]
    if bad:
        print(f"changelog.d: not an entry (start with '- **Fixed:**' etc.): {', '.join(bad)}")
        return 1
    try:
        base = git("merge-base", "HEAD", "origin/main").strip()
        before = git("show", f"{base}:CHANGELOG.md")
    except subprocess.CalledProcessError:
        print("changelog: no merge base with origin/main here; not checked")
        return 0
    added = len(unreleased(CHANGELOG.read_text()).splitlines()) - len(unreleased(before).splitlines())
    if added <= 0:
        return 0
    # Folding fragments (a release) writes there and deletes them.
    folded = git("diff", "--name-only", "--diff-filter=D", base, "--", "changelog.d")
    if folded.strip():
        return 0
    print(
        f"changelog: this branch adds {added} line(s) to CHANGELOG.md's Unreleased section. "
        "Write the entry as changelog.d/<issue-or-pr>-<slug>.md instead "
        "(see changelog.d/README.md); `just changelog` folds them at a release."
    )
    return 1


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    sys.exit({"fold": fold, "check": check}.get(cmd, lambda: (print(__doc__), 2)[1])())
