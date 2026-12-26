#!/usr/bin/env bash
# Every submodule pin must name a commit on that submodule's tracking branch
# (`branch =` in .gitmodules) on its remote.
#
# A pin to an unpushed commit already fails `git submodule update` ("reference
# is not a tree"). This catches the quieter case: a pin to a commit that is
# only on a pull-request branch. Those repositories squash or rebase on merge
# and delete the branch, so the pinned commit disappears and every later
# clone of the superproject breaks. Order: merge in the submodule first, then
# bump the pin to the merged commit.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

fail=0
while read -r key path; do
    name=${key#submodule.}
    name=${name%.path}
    branch=$(git config -f .gitmodules --get "submodule.$name.branch" || true)
    if [ -z "$branch" ]; then
        echo "FAIL $path: no 'branch =' in .gitmodules, so its tracking branch is unknown"
        fail=1
        continue
    fi
    sha=$(git ls-tree HEAD "$path" | awk '{print $3}')
    url=$(git config -f .gitmodules --get "submodule.$name.url")
    if [ ! -d "$path/.git" ] && [ ! -f "$path/.git" ]; then
        echo "FAIL $path: not checked out (git submodule update --init first)"
        fail=1
        continue
    fi
    # A shallow submodule (actions/checkout fetches submodules at depth 1)
    # cannot answer an ancestry question once the branch has moved past the
    # pin: the walk stops at the shallow boundary and `--is-ancestor` says no.
    # It passed only while every pin was its branch's tip.
    unshallow=()
    if [ "$(git -C "$path" rev-parse --is-shallow-repository)" = true ]; then
        unshallow=(--unshallow)
    fi
    git -C "$path" fetch -q "${unshallow[@]}" "$url" "+refs/heads/$branch:refs/remotes/pin-check/$branch"
    if git -C "$path" merge-base --is-ancestor "$sha" "refs/remotes/pin-check/$branch"; then
        echo "ok   $path  $sha  on $branch"
    else
        echo "FAIL $path: pinned $sha is not on $branch of $url." \
            "Merge it there first, then pin the merged commit."
        fail=1
    fi
done < <(git config -f .gitmodules --get-regexp '^submodule\..*\.path$')
exit $fail
