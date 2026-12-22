#!/bin/sh
# Installs the pre-commit hook into this clone only.
set -eu
cd "$(git rev-parse --show-toplevel)"

if shared="$(git config --get core.hooksPath)"; then
    echo "not installed: core.hooksPath is set to '$shared', which other repositories" >&2
    echo "may share. Run 'python3 scripts/check_raw_recordings.py --staged' by hand, or" >&2
    echo "call it from your own hook when working in this repository." >&2
    exit 1
fi

hooks="$(git rev-parse --git-path hooks)"
hook="$hooks/pre-commit"
if { [ -e "$hook" ] || [ -L "$hook" ]; } && ! cmp -s scripts/git-hooks/pre-commit "$hook"; then
    echo "not installed: $hook already exists and was left unchanged." >&2
    echo "Merge scripts/git-hooks/pre-commit into it, or remove it and run this again." >&2
    exit 1
fi

mkdir -p "$hooks"
cp scripts/check_raw_recordings.py "$hooks/check_raw_recordings.py"
cp scripts/git-hooks/pre-commit "$hook"
chmod +x "$hook"
echo "installed $hook"
