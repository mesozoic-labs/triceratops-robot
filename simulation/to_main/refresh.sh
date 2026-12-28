#!/bin/bash
# The robot's design in, a finished bundle for the main repository out.
#
#   ./refresh.sh --work FOLDER [options]
#
#   --work FOLDER       the folder that setup.sh has made. Everything is written there, nothing in this repository
#   --commit COMMIT     take the robot as that commit of this repository holds it, and record its name. HEAD works too.
#                       Without it: the files as they are, and the record says that no commit holds them
#   --only STEP,STEP    run only these steps: model, pins, files, snapshot, freeze, old, panels, causes, holds, report,
#                       checks
#   --quick             model, pins, files and snapshot. The simulated walks stay as they are (then not from this model)
#   --short             every way to fill the mass reserve on the official panels, but errors and disturbances only with
#                       the planned parts, and the hardest of them with the worst filling. Enough while the design
#                       still changes. Take all of them for the bundle
#   --try               everything, but only two episodes of each kind, and the tables go to FOLDER/try instead of the
#                       real texts. It shows that all steps go through. Its numbers say nothing
#   --jobs N            simulations side by side (default 2)
#   --robot-repo PATH   another checkout of triceratops-robot than this one
#
# Steps. The first four are refresh_robot.py of the main repository, which its docstring explains:
#   model      derive the training model from simulation/triceratops60.xml
#   pins       numbers that recipes and tests hold about this robot, measured again
#   files      both plant manifests, species catalog, the robot's own golden capture
#   snapshot   every digest of every model (about 2 minutes on a free computer, 13 on a busy one)
#   freeze     copy this state to trees/<id>. Everything is measured there, so the clone may change meanwhile
#   old        the walks and the hold of the robot that main has today, once
#   panels     every simulated walk, with every filling of the mass reserve, and a few with a walk as stiff as the robot
#              is heavy: about 4.5 s of processor time for each. The plan is in measure/all_panels.py. measure/count.py
#              says how many there are and how many are left
#   causes     what makes the drives warm and what helps, 16 walks for each change
#   holds      the official hold: six headings once, one heading for every other filling
#   report     fill the tables and sentences in ROBOT_PILOT.md and PULL_REQUEST.md, and data/robot_guide_panels.json
#   checks     tests about this robot, linters (half an hour)
#
# The id is the checksum of the model. If the walk or its settings have changed, a checksum of them follows. Results
# stand in results/<id>, so those of two designs never mix. Finished simulations are not repeated: after an interruption
# run the same command again. Nothing is committed and nothing is pushed. At the end the script says what you have to
# look at yourself.
set -euo pipefail
HERE=$(dirname "$(readlink -f "$0")")
ROBOT_REPO=$(readlink -f "$HERE/../..")
WORK=
COMMIT=()
ALL=model,pins,files,snapshot,freeze,old,panels,causes,holds,report,checks
STEPS=$ALL
JOBS=2
SHORT=()
TRY=
usage() { sed -n '2,/^set -/p' "$HERE/refresh.sh" | sed '$d'; exit 2; }
while [ $# -gt 0 ]; do
  case $1 in
    --work) WORK=$(readlink -f "$2"); shift 2 ;;
    --robot-repo) ROBOT_REPO=$(readlink -f "$2"); shift 2 ;;
    --commit) COMMIT=(--commit "$2"); shift 2 ;;
    --only) STEPS=$2; shift 2 ;;
    --quick) STEPS=model,pins,files,snapshot; shift ;;
    --short) SHORT=(--short); shift ;;
    --try) TRY=yes; SHORT=(--short); shift ;;
    --jobs) JOBS=$2; shift 2 ;;
    *) usage ;;
  esac
done
[ -d "${WORK:-/nowhere}/repo" ] || { echo "--work: name the folder that setup.sh has made"; exit 2; }
[ -f "$WORK/repo/environments/triceratops_horridus/scripts/refresh_robot.py" ] || {
  echo "$WORK/repo has no refresh_robot.py. It comes with the first bundle: see section 2 of SEND_TO_MAIN.md"
  exit 2
}
for step in ${STEPS//,/ }; do
  [[ ",$ALL," == *",$step,"* ]] || { echo "There is no step $step"; exit 2; }
done
does() { [[ ",$STEPS," == *",$1,"* ]]; }
say() { printf '\n%s  %s\n' "$(date +%T)" "$*"; }

. "$WORK/env/bin/activate"
REPO=$WORK/repo
RESULTS=$WORK/results
PILOT=$REPO/environments/triceratops_horridus/ROBOT_PILOT.md
REQUEST=$WORK/PULL_REQUEST.md
export OMP_NUM_THREADS=1 PYTHONPATH="$REPO"
[ -f "$REQUEST" ] || cp "$HERE/pull_request.md" "$REQUEST"
mkdir -p "$RESULTS" "$WORK/trees"
if [ -n "$TRY" ]; then
  export BENCH_FIRST=2
  RESULTS=$WORK/try/results
  mkdir -p "$RESULTS"
  # The report looks for both robots beside the results.
  ln -sfn "$WORK/old" "$WORK/try/old"
  ln -sfn "$WORK/trees" "$WORK/try/trees"
  # The old robot's real walks serve for a trial too, if they are there.
  if [ -d "$WORK/results/old" ]; then ln -sfn "$WORK/results/old" "$RESULTS/old"; fi
  cp "$PILOT" "$REQUEST" "$WORK/try/"
  PILOT=$WORK/try/ROBOT_PILOT.md REQUEST=$WORK/try/PULL_REQUEST.md
fi
cd "$REPO"

steps=()
for step in model pins files snapshot; do does $step && steps+=("$step"); done
if [ ${#steps[@]} -gt 0 ]; then
  say "${steps[*]}: from $ROBOT_REPO"
  nice python -m environments.triceratops_horridus.scripts.refresh_robot --robot-repo "$ROBOT_REPO" "${COMMIT[@]}" \
    --only "${steps[@]}"
fi

id=$(python "$HERE/measure/model_id.py" "$REPO" --among "$WORK/trees")
TREE=$WORK/trees/$id
OUT=$RESULTS/$id
if does freeze; then
  if [ -e "$TREE" ] && [ "$(python "$HERE/measure/model_id.py" "$REPO")" != "$id" ]; then
    say "freeze: the same numbers as in $TREE, but for noise in the last digits. Its walks stay valid"
  else
    say "freeze: this state in $TREE"
    rm -rf "$TREE.new"
    mkdir -p "$TREE.new"
    tar --exclude=__pycache__ -cf - configs environments pyproject.toml media/species.generated.json |
      tar -xf - -C "$TREE.new"
    # The robot's own files too, because they go on changing while the walks are simulated.
    python "$HERE/measure/sources.py" --tree "$REPO" --robot-repo "$ROBOT_REPO" --into "$TREE.new"
    if diff -rq -x __pycache__ "$TREE" "$TREE.new" > /dev/null 2>&1; then
      rm -rf "$TREE.new"
    else  # The same model and walk with other texts or tests: a new copy, and the results stay valid.
      rm -rf "$TREE"
      mv "$TREE.new" "$TREE"
    fi
  fi
fi

panels() {
  nice python "$HERE/measure/all_panels.py" --tree "$TREE" --old "$WORK/old" --results "$RESULTS" \
    --robot-repo "$ROBOT_REPO" --jobs "$JOBS" "$@"
}
if does old; then
  say "the robot that main has today"
  TREE=$WORK/old panels old
fi
if does panels; then
  say "panels on $id"
  panels walks "${SHORT[@]}"
fi
if does causes; then
  say "causes on $id"
  panels causes
fi
if does holds; then
  say "holds on $id"
  panels holds
fi

if does report; then
  say "report on $id"
  cd "$HERE/measure"
  if [ -z "$TRY" ]; then
    # Exit code 3: walks are still missing. Then the tables below say so, and data/robot_guide_panels.json stays.
    nice python guide_data.py --tree "$REPO" --results "$RESULTS" --model "$id" --check 1 || [ $? = 3 ]
  fi
  nice python report.py --results "$RESULTS" --model "$id" --robot-repo "$ROBOT_REPO" --into "$PILOT" "$REQUEST" \
    --json "$OUT/summary.json"
  cd "$REPO"
fi

if does checks; then
  say "checks: tests, linters"
  without=()
  nice python -m environments.shared.symmetry --check
  nice python -m environments.shared.species_catalog --check
  nice python -m environments.shared.plant_contract --check
  # A trial leaves main's file of walks alone, so the walks in it belong to another robot.
  [ -z "$TRY" ] || without=(--ignore environments/triceratops_horridus/tests/test_robot_guide_panels.py)
  nice python -m pytest -q -p no:cacheprovider "${without[@]}" environments/triceratops_horridus/tests \
    environments/shared/tests/test_plant_contract_*.py environments/shared/tests/test_species_catalog.py \
    environments/shared/tests/test_mjcf_assets.py environments/shared/tests/test_plant_saturation_pins.py \
    environments/shared/tests/test_none_stage_rollout_golden.py environments/shared/tests/test_episode_physics.py \
    environments/shared/tests/test_statue_constant_freshness.py environments/shared/tests/test_robot_*.py \
    environments/shared/tests/test_gait_robot_*.py environments/shared/tests/test_curriculum_robot_health.py \
    environments/shared/tests/test_heading_free_observation.py environments/shared/tests/test_gait_morphology.py \
    environments/shared/tests/test_quadruped_hold_gates.py environments/shared/tests/test_species_integration.py
  # The folders that CONTRIBUTING.md names.
  code=(environments/ examples/ tools/ notebook_support/ .github/scripts/ conftest.py)
  ruff check "${code[@]}" notebooks/
  ruff format --check "${code[@]}" notebooks/
  nice mypy "${code[@]}" --ignore-missing-imports
fi

say "done. Look at these yourself:"
cat <<END
  git -C $REPO status --short                 what changed. Nothing is committed and nothing is pushed
  cd $HERE/measure && python report.py --results $RESULTS --model $id
                                              every table on the screen
  the counters and their note in configs/plant_versions.toml, if main has moved on or the reasons changed
  every place where a text says "Read this again": somebody wrote it for another robot (report names them)
END
