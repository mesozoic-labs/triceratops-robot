#!/bin/bash
# Makes the folder in which a bundle for the main repository is put together.
#
#   ./setup.sh FOLDER [REPOSITORY [BRANCH]]
#
#   repo   mesozoic-labs, on the branch that becomes the pull request. BRANCH, or a new one named robot-bundle
#   old    mesozoic-labs at the commit where that branch leaves main, to compare with
#   env    a Python environment that holds what mesozoic-labs needs, 1.5 GB
#
# REPOSITORY is https://github.com/mesozoic-labs/mesozoic-labs if you do not name another one, for example your fork.
# What is there already stays as it is. Nothing is pushed.
set -euo pipefail
[ $# -ge 1 ] || { sed -n '2,/^set -/p' "$0" | sed '$d'; exit 2; }
mkdir -p "$1"
cd "$1"
[ -d repo ] || git clone "${2:-https://github.com/mesozoic-labs/mesozoic-labs}" repo
if [ -n "${3:-}" ]; then
  git -C repo checkout "$3"
elif [ "$(git -C repo branch --show-current)" = main ]; then
  git -C repo checkout -b robot-bundle
fi
[ -d old ] || git -C repo worktree add --detach "$PWD/old" "$(git -C repo merge-base HEAD origin/main)"
if [ ! -d env ]; then
  python3.12 -m venv env 2>/dev/null || python3 -m venv env
  env/bin/python -m pip install -q --upgrade pip
  # The PyTorch that main's CONTRIBUTING.md names, without its parts for a graphics card: that saves several gigabytes.
  torch=$(grep -o 'torch==[0-9.]*' repo/CONTRIBUTING.md | head -1)
  env/bin/python -m pip install -q --index-url https://download.pytorch.org/whl/cpu "${torch:-torch}"
  (cd repo && ../env/bin/python -m pip install -q -c constraints.txt -e ".[all]" pyyaml)
fi
echo "ready: $PWD"
