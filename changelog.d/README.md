# Changelog fragments

A pull request does not edit `CHANGELOG.md`. It adds one file here, named
`<issue-or-pr>-<slug>.md` (for example `201-monitor-growth.md`), holding its
entry exactly as it will read in the changelog:

```markdown
- **Fixed:** what was wrong, what is true now, and the issue (#201).
```

Start with `- **Fixed:**`, `- **Added:**` or `- **Changed:**` (also
`Removed`, `Deprecated`, `Security`), wrapped at about 75 columns like the
existing entries. One fragment per change; a PR with two changes may add two.

When a release is cut, `just changelog` folds every fragment into the
`## Unreleased` section of `CHANGELOG.md`, in file-name order, and deletes
them. `just check` (`just check-changelog`) fails a branch that adds lines to
`## Unreleased` directly.

Why: every PR used to add its entry at the top of `## Unreleased`, so any two
open PRs conflicted there, and each merge left the others needing a merge of
`main` by hand.
