#!/bin/bash
# Main's tests, one file after the other, so that you can stop and go on, and a slow file does not hold up the others.
#
#   suite.sh CHECKOUT LOGFOLDER [SECONDS [PART PARTS]]
#
# SECONDS is the longest time for one file, 3600 if you leave it out. A file that needs more gets the exit code 124 and
# is run again the next time: begin with a short limit and end with a long one. Any other file that has finished is not
# run again. For two processes side by side start one with PART 0 and one with PART 1, both with PARTS 2. First come the
# files that speak of the Triceratops, then those that go through all models or read what a bundle changes, then all
# others. The failures: grep -h '^FAILED\|^ERROR' LOGFOLDER/*.log
set -u
tree=$(readlink -f "$1"); mkdir -p "$2"; logs=$(readlink -f "$2"); limit=${3:-3600}; part=${4:-0}; parts=${5:-1}
cd "$tree" || exit 2
export PYTHONPATH=$tree OMP_NUM_THREADS=1 MUJOCO_GL=${MUJOCO_GL:-osmesa}
near='plant_versions|plant_manifest|digest_snapshot|species\.generated|species_catalog|CHANGELOG|PLANT_CONTRACT'
near+='|episode_physics|randomize_|command_tracking_panel|REPOSITORY_ROOT|rglob|glob\(|env_class\(|model_ids|registered'
mapfile -t all < <(git ls-files 'environments/*/tests/test_*.py')
mapfile -t robot < <(grep -l -i triceratops "${all[@]}")
mapfile -t others < <(grep -L -i triceratops "${all[@]}")
mapfile -t files < <(printf '%s\n' "${robot[@]}"; grep -l -E "$near" "${others[@]}"; grep -L -E "$near" "${others[@]}")
echo "${#files[@]} files, ${#robot[@]} of them about the Triceratops"
for ((i = part; i < ${#files[@]}; i += parts)); do
  file=${files[i]}
  log=$logs/$(tr / . <<< "${file%.py}")
  [ -f "$log.code" ] && [ "$(cat "$log.code")" != 124 ] && continue
  started=$(date +%s)
  timeout -k 10 "$limit" python -m pytest -q -p no:cacheprovider --tb=short -rf "$file" > "$log.log" 2>&1
  echo $? > "$log.code"  # 0 passed, 1 some failed, 5 nothing collected. Anything else: the run itself broke
  seconds=$(($(date +%s) - started))
  echo "$(date +%T) exit $(cat "$log.code") after $seconds s: $file, $(tail -1 "$log.log" | cut -c1-90)"
done
