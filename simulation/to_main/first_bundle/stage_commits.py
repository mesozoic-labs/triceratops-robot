"""Puts the branch of the first bundle together again, in its five commits.

    python3 stage_commits.py --work FOLDER [--trailer "Key: value"] [--take]

Use it after every refresh, so that each commit keeps the files that belong to it and can be read alone. FOLDER is the
one that setup.sh has made, with the bundle's branch checked out in repo/. The commits are made in a work tree beside
it, stage/, with the messages in message-1.txt to message-5.txt. Then both trees have to be equal, and --take puts the
branch in repo/ on the new commits. No file in repo/ is touched, and nothing is pushed. --trailer adds a line at the end
of every message, for example Signed-off-by, and may stand there several times.

Delete this folder when the first bundle has been merged.
"""

from __future__ import annotations

import argparse
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROBOT = "environments/triceratops_horridus"
SHARED = "environments/shared"
TESTS = f"{SHARED}/tests"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--work", type=Path, required=True, help="the folder that setup.sh has made")
parser.add_argument("--trailer", action="append", default=[], help="a line for the end of every message")
parser.add_argument("--take", action="store_true", help="put the branch in repo/ on these commits")


def git(tree: Path, *command: str) -> str:
    return subprocess.run(["git", *command], cwd=tree, check=True, capture_output=True, text=True).stdout


def swapped(text: str, old: str, new: str) -> str:
    if text.count(old) != 1:
        raise SystemExit(f"stands {text.count(old)} times in the text instead of once: {old!r}")
    return text.replace(old, new)


def contents(repo: Path, before: list[str], changed: set[str]) -> list[dict[str, str]]:
    """What each commit writes. A file whose text grows with a later commit has an earlier text here."""

    def final(path: str) -> str:
        return (repo / path).read_text(encoding="utf-8")

    def stood(number: int, path: str) -> str:
        """The text that commit number 1 to 5 of the branch holds until now."""
        return git(repo, "show", f"{before[number - 1]}:{path}")

    rating = f"{TESTS}/test_gait_robot_ratings.py"
    first = {
        path: stood(1, path)
        for path in ("docs/PLANT_CONTRACT.md", f"{SHARED}/episode_physics.py", f"{TESTS}/test_episode_physics.py")
    }
    # The second of these explains the edit of the first, with its checksum.
    first |= {path: final(path) for path in (f"{SHARED}/base_env.py", f"{TESTS}/test_assemble_recovery_profile.py")}
    second = {
        f"{TESTS}/{name}": final(f"{TESTS}/{name}")
        for name in (
            "robot_bench_fixture.py",
            "test_robot_calibration.py",
            "test_robot_load_replay.py",
            "test_robot_profile_ratings.py",
        )
    }
    second[rating] = swapped(final(rating), "assert len(folded) == 5", "assert len(folded) == 4")
    third = {path: stood(3, path) for path in ("docs/PLANT_CONTRACT.md", f"{ROBOT}/README.md")}
    third[f"{ROBOT}/scripts/derive_robot_model.py"] = swapped(
        final(f"{ROBOT}/scripts/derive_robot_model.py"),
        "``refresh_robot.py`` runs this script and writes everything else that a new model\nneeds.\n",
        "docs/PLANT_CONTRACT.md says what else a new model needs.\n",
    )
    third[f"{ROBOT}/tests/test_robot_env.py"] = swapped(
        final(f"{ROBOT}/tests/test_robot_env.py"),
        "refresh_robot --robot-repo CLONE",
        "derive_robot_model --robot-repo CLONE",
    )
    fourth = [
        f"{SHARED}/command_tracking_panel.py",
        f"{ROBOT}/ROBOT_PILOT.md",
        f"{ROBOT}/data/robot_guide_panels.json",
        f"{ROBOT}/scripts/guide_panels.py",
        f"{ROBOT}/tests/test_robot_guide_panels.py",
    ]
    fifth = ["CHANGELOG.md", f"{ROBOT}/scripts/refresh_robot.py", f"{ROBOT}/tests/test_robot_refresh.py"]
    whole = {f"{SHARED}/base_env.py", f"{TESTS}/test_assemble_recovery_profile.py"}
    rest = {path: final(path) for path in sorted(changed - whole - {*fourth, *fifth, *third})}
    return [
        first,
        second,
        rest | third,
        {path: final(path) for path in fourth if (repo / path).exists()},
        {path: final(path) for path in (*fifth, *third)},
    ]


def main() -> int:
    args = parser.parse_args()
    repo, stage = args.work.resolve() / "repo", args.work.resolve() / "stage"
    start = git(repo, "merge-base", "HEAD", "origin/main").strip()
    before = git(repo, "rev-list", "--reverse", f"{start}..HEAD").split()
    if len(before) != 5:
        raise SystemExit(f"{repo} has {len(before)} commits after main instead of the five of the first bundle")
    changed = set(git(repo, "diff", "--name-only", start).split())
    changed |= set(git(repo, "ls-files", "--others", "--exclude-standard").split())
    commits = contents(repo, before, changed)
    if not stage.exists():
        git(repo, "worktree", "add", "--detach", str(stage), start)
    git(stage, "reset", "-q", "--hard", start)
    git(stage, "clean", "-qfd")
    trailers = [word for line in args.trailer for word in ("--trailer", line)]
    for number, files in enumerate(commits, 1):
        for path, text in files.items():
            (stage / path).parent.mkdir(parents=True, exist_ok=True)
            (stage / path).write_text(text, encoding="utf-8")
        git(stage, "add", "-A")
        git(stage, "commit", "-q", "-F", str(HERE / f"message-{number}.txt"), *trailers)
        print(git(stage, "log", "-1", "--format=%h %s", "--shortstat").replace("\n\n", " ").strip())
    skip = ("__pycache__", ".git", ".*_cache", "*.egg-info")
    left = subprocess.run(
        ["diff", "-rq", *(word for name in skip for word in ("-x", name)), str(stage), str(repo)],
        capture_output=True,
        text=True,
    ).stdout
    if left:
        print(left)
        return 1
    print("both trees are equal")
    if args.take:
        git(repo, "reset", "-q", git(stage, "rev-parse", "HEAD").strip())
        print(git(repo, "status", "--short", "--branch").strip())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
