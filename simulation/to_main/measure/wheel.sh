#!/bin/bash
# The package of a checkout, built and checked as main's CI does it: wheel.sh CHECKOUT WORKFOLDER
set -euo pipefail
tree=$(readlink -f "$1")
rm -rf "$2"
mkdir -p "$2"
out=$(readlink -f "$2")
export TMPDIR=$out/tmp
mkdir -p "$TMPDIR"
git -C "$tree" archive HEAD --prefix=source/ | tar -x -C "$out"  # nothing but the committed files
python3 -m venv "$out/build"
"$out/build/bin/python" -m pip install -q build
cd "$out/source"
"$out/build/bin/python" -m build -q --outdir "$out/dist" > "$out/build.log" 2>&1 || {
  tail -20 "$out/build.log"
  exit 1
}
python3 -m venv "$out/wheel"
"$out/wheel/bin/python" -m pip install -q "$out"/dist/*.whl -c constraints.txt
"$out/wheel/bin/python" -m pip check
git -C "$tree" ls-files 'configs/*.toml' 'configs/*.json' > "$out/tracked-configs.txt"
cd "$out"
"$out/wheel/bin/python" -I "$out/source/.github/scripts/verify_wheel.py" tracked-configs.txt
