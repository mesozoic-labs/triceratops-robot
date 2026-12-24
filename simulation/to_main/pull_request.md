# (What changes about the robot, in one line)

<!-- BY HAND for model none -->
(What is not ready yet and why, or nothing. Which numbers will still change?)
<!-- END BY HAND -->

<!-- BEGIN GENERATED: verdict -->
<!-- END GENERATED: verdict -->

**Walks that were trained before this change no longer work.** Training starts again with standing.

<!-- BY HAND for model none -->
(Should a long training start now, or wait for the next change?)
<!-- END BY HAND -->

## What changes, and why

The robot is designed in a [repository of its own](https://github.com/mesozoic-labs/triceratops-robot). A program takes
masses, joints and stops from there, so nobody has to copy numbers by hand.

<!-- BEGIN GENERATED: glance -->
<!-- END GENERATED: glance -->

The robot's repository lists [every number that differs from the model of December 2026, with its
reason](https://github.com/mesozoic-labs/triceratops-robot/blob/main/simulation/CHANGES.md).

<!-- BEGIN GENERATED: differences -->
<!-- END GENERATED: differences -->

<!-- BY HAND for model none -->
(Why was it changed? What can a reader not see in the lines above?)
<!-- END BY HAND -->

<!-- BEGIN GENERATED: same -->
<!-- END GENERATED: same -->

No other animal changes by a single digit, and the living *Triceratops* does not either.

### How sure is the weight?

<!-- BEGIN GENERATED: weights -->
<!-- END GENERATED: weights -->

## Does it stand and walk?

These are simulated walks without a policy. The robot follows the fixed walking pattern that every training starts from.

<!-- BEGIN GENERATED: mass cases -->
<!-- END GENERATED: mass cases -->

**How to read the loads:** 1.0 is what a drive can give without a pause. That limit is an assumption until the motor rig
has measured a drive. Heat grows with the square of the load. The test in this repository does not look at loads, so
"passed" does not mean that the drives stay cool. Speed, slip and the mean load are those of the 80 other episodes.

## What makes the drives warm, and what would help

Each row changes only what its name says, and walks the same 16 episodes: the first eight of Follow and of Locomote.
They load the drives more than the mean in the large table, so compare these rows only with each other.

<!-- BEGIN GENERATED: causes -->
<!-- END GENERATED: causes -->

<!-- BEGIN GENERATED: reasons -->
<!-- END GENERATED: reasons -->

## What else the walk has to stand

<!-- BEGIN GENERATED: tolerance -->
<!-- END GENERATED: tolerance -->

Every fall, and every condition that the new robot bears worse than the old one:

<!-- BEGIN GENERATED: weaker -->
<!-- END GENERATED: weaker -->

`ROBOT_PILOT.md` has every row of this, and says how each disturbance is made.

## What the robot refuses and the training does not know

The robot's own controller limits angles, speeds and torques. The full comparison is in `ROBOT_PILOT.md`.

<!-- BEGIN GENERATED: fast -->
<!-- END GENERATED: fast -->

## What was not final, and what nobody has measured

<!-- BY HAND for model none -->
(What has been built and weighed since the last bundle? Which parts are not drawn yet? Which motor data are still
assumptions?)
<!-- END BY HAND -->

## For the reviewer

<!-- BY HAND for model none -->
(The robot's counters and the number of their note in `configs/plant_versions.toml`. What changed in code that other
animals share?)
<!-- END BY HAND -->
