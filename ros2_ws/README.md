# The computer's side: ROS 2 and the measuring tools

This folder holds everything that runs on the computer: a PC with Ubuntu 24.04 for the motor rig and the first leg,
later the Jetson inside the robot. The [Teensy](../firmware/README.md) keeps the motors safe. The computer decides
where they go.

**Status:** all of it runs against the virtual board, the real program of the Teensy with simulated motors. No real
motor has ever been moved by it.

[Chapter 6](../docs/guide/06-set-up-the-computer.md) installs the computer. You need ROS 2 only for the leg and the
robot. The measuring tools run without it.

## Try it now, without any hardware

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
ros2 launch trike_bringup robot.launch.py profile:=leg virtual:=true
```

RViz opens and shows one hind leg. It hangs limp. In a second terminal, after `source install/setup.bash`:

```bash
ros2 service call /trike/arm std_srvs/srv/Trigger      # the motors hold where they are
ros2 run trike_motion move stand
ros2 run trike_motion move circle
ros2 service call /trike/sit std_srvs/srv/Trigger      # the leg sinks and goes limp
```

End everything with Ctrl-C in the first terminal. The leg sits down, and all programs end together. A closed window or a
`kill` of the launch ends its programs too.

Press a virtual stop button in the middle of a motion: `echo stop > /tmp/trike_board.control`. The power goes at once,
as on the leg's stand, and the leg drops limp. With `profile:=robot` it goes up to 1.5 s later, so that the robot can
sit down first. From then on `/trike/arm` refuses and says why. Turn the button back and clear the fault, then it works
again. The virtual board presses START by itself.

```bash
echo release > /tmp/trike_board.control
ros2 service call /trike/clear std_srvs/srv/Trigger
```

The same with the real leg: `virtual:=false`. Do not start there.
[Chapter 13](../docs/guide/13-zero-and-test-the-leg.md) says what comes before.

## The packages

| Package | What it does | Language |
| --- | --- | --- |
| [`trike_description`](src/trike_description) | What the robot looks like and how it moves: links, joints, limits, masses. Two models, the whole robot and one hind leg on its stand. **Written by a program** from [`robot.yaml`](../robot/robot.yaml), [`expression.yaml`](../robot/expression.yaml) and `bodies.yaml` | URDF, xacro |
| [`trike_hardware`](src/trike_hardware) | The driver between `ros2_control` and the Teensy | C++ |
| [`trike_bringup`](src/trike_bringup) | Starts everything: `robot.launch.py`, the controllers' settings, the services `/trike/arm` and `/trike/sit` | Python |
| [`trike_motion`](src/trike_motion) | Slow test motions for one leg | Python |
| [`trike_bench`](src/trike_bench) | The measuring tools for the motor rig and the first leg. Works without ROS, on Windows and macOS too | Python |

## How the pieces talk

```mermaid
flowchart TB
    yaml["robot/robot.yaml<br>robot/link.yaml"]
    subgraph pc ["Computer (PC, later the Jetson)"]
        move["trike_motion<br>move stand, circle, ..."]
        ctl["leg_controller<br>(joint trajectories)"]
        op["operator<br>/trike/arm, /trike/sit"]
        drv["trike_hardware<br>100 commands a second"]
        bench["trike_bench<br>measuring tools"]
        rviz["RViz"]
    end
    subgraph box ["Teensy, or the virtual board"]
        fw["firmware<br>limits, stop, faults,<br>500 times a second"]
    end
    motors["Motors"]
    yaml -. "python robot/generate.py" .-> drv
    yaml -. "python robot/generate.py" .-> fw
    yaml -. "python robot/generate.py" .-> bench
    move -- "action follow_joint_trajectory" --> ctl
    ctl -- "position, velocity" --> drv
    op -- "switches on and off" --> drv
    drv -- "/joint_states, /diagnostics" --> rviz
    drv == "USB" ==> fw
    bench == "USB, never at the same time" ==> fw
    fw == "CAN" ==> motors
```

- **Only one program can have the board.** While ROS runs, the measuring tools are refused, and the other way round. A
  second launch on the same computer is refused too.
- **Only programs on the same computer reach the robot.** Otherwise somebody who practices with the virtual leg in the
  same Wi-Fi could start the motors of the real one. `network:=true` at the launch lets the other computers in.
- **Both sides must come from the same version of `robot.yaml` and `link.yaml`.** They compare a fingerprint first.
  After a change: `python robot/generate.py`, `colcon build`, and flash the Teensy again. The build refuses if you
  forget the first step.
- **The Teensy never trusts the computer.** It holds every command inside the joint's limits. When no command comes for
  0.1 s, the leg sits down by itself.

### What the driver offers

| | Names |
| --- | --- |
| Commands for each joint | `position`, `velocity`, `effort`, `kp`, `kd`. NaN means "stay as it is": without a position the joint holds where it stands, without gains it takes those of `gains:=stand` or `walk` |
| States for each joint | `position`, `velocity`, `effort` |
| Sensors | `power` (voltage and current of the 48 V line), `temperature` (each motor, and four sensors on the housings), on the robot also `imu` |
| Services | `/trike/clear` forgets a fault after a person has looked. `/trike/why` says what is in the way. `/trike/give_up` is for `/trike/sit`, which uses it to end an arming that is still under way |
| Diagnostics | `/diagnostics`: state, stop line, faults in words, each motor |

### Who may move a leg

A leg must never move because of an old command. So the driver has rules that hold for every controller:

- **When the motors start, every joint holds where it is.** Nobody who was switched on before that is listened to. The
  leg may hang somewhere else than when that controller sent its last command.
- **A controller that is switched on later has to begin where the leg is:** every joint within 0.15 rad (9°), with less
  than 20 rpm and 3 N·m. It gets all its joints at the same moment. Until then they hold, and the driver writes which
  joint is how far away.
- **No joint's target runs faster than 1.5 rad/s (86° a second),** whatever anybody sends. `fastest:=0` at the launch
  takes this limit away, for a policy that has proven itself in simulation. Its way to the first command stays slow.

`/trike/arm` takes the joints away from everybody, starts the motors and gives them to `leg_controller`. It refuses
while a program still sends motions to that controller, and says which one. `/trike/sit` is never refused. It also ends
an arming that is under way, and it has the last word: for 3 seconds after it nobody arms. Two people may type `arm` and
`sit` in two terminals, and `ros2` needs a second or more to start. So the older word may arrive after the newer one.

Neither of them makes a leg safe to touch. For that the 48 V have to be gone: red button, then look at the voltmeter.

### When something fails

Switching the driver on arms the motors, switching it off lets the leg sit down. A red button takes the power away: at
once on the leg's stand, after 1.5 s in the robot. If a motor or the cable fails, the Teensy decides what the leg does,
and the driver reports it. It goes to the state "unconfigured" when the board is
gone, and to "inactive" when the board has stopped by itself. Nothing starts again on its own: a person looks for the
reason, calls `/trike/clear`, presses START, and calls `/trike/arm`.

## How to add something

The robot shall be more than a machine that walks. These are the places where the rest plugs in. None of it exists yet.

**A posture of the body** (higher, lower, leaning, bowing, twisting). A new file `trike_motion/trike_motion/posture.py`
beside `motions.py`, with a program that takes the six numbers `forward`, `left`, `up`, `lean`, `bow` and `twist` from
a topic. [`cad/body/posture.py`](../cad/body/posture.py) already turns them into joint angles and says which limit
comes first: use that, do not write a second one. The way to the motors is the same `leg_controller` that `move` uses.
[`docs/expression.md`](../docs/expression.md#for-ros-2) has the rules: refuse a posture while a foot is in the air,
check all six numbers together, and shorten all of them by the same share if one goes too far.

**Neck, jaw, eyelids, brows and tail.** Their joints are in the robot's model already and move in RViz: `ros2 launch
trike_description show.launch.py`. To make them real:

1. Write a driver that speaks the messages of their board. For the head these are described in
   [`firmware/head/LINK.md`](../firmware/head/LINK.md), with a finished Python package.
2. Add a second `<ros2_control>` part to `trike_description/urdf/robot.xacro`. A comment marks the place.
3. Add its controller to `trike_bringup/config/robot.yaml`, and take its joints out of `extra_joints` there. That list
   holds the joints that nobody drives yet.

They hang on their own board and their own cable. So the legs keep standing when the head's program crashes.

**Eyes, light, sound, touch and breathing.** Ordinary nodes with topics of their own.
[`robot/expression.yaml`](../robot/expression.yaml) lists all channels under `channels`. Breathing is a posture: a slow
change of `up`.

**A trained policy.** Write it as a `ros2_control` controller that takes `position`, `kp` and `kd` of the twelve leg
joints and reads the joint states and the `imu`. It then runs in step with the driver, without topics in between. For a
first try a node that publishes to a `forward_command_controller` will do. Let it begin in the pose in which the robot
stands, or [the driver does not listen to it](#who-may-move-a-leg). The Teensy draws a straight line from one
command to the next, as the simulation does in training. That costs up to 10 ms of delay, 5 ms on average, and belongs
into the training.

**A joint, a limit, a motor.** Never here. Change [`robot/robot.yaml`](../robot/robot.yaml), run `python
robot/generate.py`, and everything follows: CAD, firmware, model, tools. The tests say if something does not fit.

**A new measurement.** One function that measures and one that works out the result, as in
`trike_bench/trike_bench/free.py`, and one line in `COMMANDS` in `cli.py`. Prove the analysis on the virtual board,
whose true values the test knows.

## Tests

```bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

They start the virtual board by themselves. Among other things they press the stop button in the middle of a motion,
pull the USB cable, take a motor away, kill and freeze the program, and check that the contactor opens each time. They
say `sit` while the motors start, let an old controller go on sending, and follow the answers of `/trike/arm` out of
every fault. All of them take about a quarter of an hour (measured on four busy cores).

| What is tested | How well |
| --- | --- |
| The model's feet against the two simulations of the robot (this repository's and the one for training) | 1,000 random poses, all four feet: less than 0.1 mm apart |
| Every number that a tool finds on a simulated motor, against the truth of the simulation | within the error that the tool itself states |

Some tests are skipped unless you have what they need: the Python package `mujoco`, the path of the training model's
XML file in `TRIKE_TRAINING_MODEL`, and the folder of the training project in `TRIKE_TRAINING_PROJECT`.
