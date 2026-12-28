# Software of the PLEM trial

PLEM is WIM's open software that drives motors over EtherCAT. The trial asks whether it can drive ours. This folder
holds what could be done on a computer alone: PLEM was built, our two motors were described to it, and it ran against
motors that exist only in a program. **No motor has been connected.** The plan and its steps are in the [README one
folder up](../README.md).

## What came out

| Question | Answer |
| --- | --- |
| Does PLEM build on an ordinary PC? | Yes, unchanged: x86-64, 15 minutes with two processor cores |
| Do its own tests pass? | 1,548 of 1,560. 11 are skipped, 1 fails because it wants to load a file from the network. A second build gave the same, but for a test of timing that failed on the busy computer and then passed ten times |
| Does it accept our motors? | **No.** They report product code 0, and PLEM refuses that. Three changed lines help: [the patch](product_code_zero.patch) |
| Do the drive files work otherwise? | Yes, on the simulated line: by speed, by angle and by torque |
| Does everything fit that PLEM takes for granted? | No: [premises.md](premises.md). It does not limit the torque in two of three modes, and it wants a brake |
| What does the motor get when something stops? | [stops.md](stops.md). In four cases nothing, and only the drive decides |
| Which computer? | A PC with an Intel I210 card and Ubuntu's real-time kernel: [computers.md](computers.md) |
| How to compare the delay with our own way? | [measure-delay.md](measure-delay.md) |

## The files

| File | What it does |
| --- | --- |
| [`../drives/`](../drives/) | The drive files: X4 alone, X6 alone, both on one line. Each value names its source |
| [`drive_file.py`](drive_file.py) | Makes a copy with another mode, or one file for several motors |
| [`run_simulated.sh`](run_simulated.sh) | Starts PLEM on the simulated line |
| [`simulated_bus.cpp`](simulated_bus.cpp) | The simulated line: stands in for the library of the EtherCAT master |
| [`turn.py`](turn.py) | Turns the motors that a running PLEM holds, real or simulated, and shows what PLEM reads |
| [`stop_times.py`](stop_times.py) | Tries each kind of stop and prints when the motor gets which word |
| [`record_delay.py`](record_delay.py), [`delay.py`](delay.py) | Record torque steps, and work out the delay |
| [`record_stop.py`](record_stop.py), [`last_push.py`](last_push.py) | Kill PLEM, freeze it or have the cable pulled, and work out how long the motor goes on pushing |
| [`rig_board.py`](rig_board.py), [`plem_node.py`](plem_node.py) | Their connections to the rig's Teensy and to PLEM |
| [`sim_teensy.py`](sim_teensy.py) | A simulated Teensy with a load cell, to try the recorders |
| [`test_software.py`](test_software.py) | The tests |
| [`environment.yaml`](environment.yaml) | The packages that PLEM needs |
| [`product_code_zero.patch`](product_code_zero.patch) | Our change to PLEM for motors that report product code 0 |

## Set it up

This needs Linux on x86-64, about 6 GB and no motor. Nothing goes into the kernel, and only the first line needs root
rights. For a real motor, follow [computers.md](computers.md) instead.

1. Get the tools and [micromamba](https://mamba.readthedocs.io/en/latest/installation/micromamba-installation.html).
   Then, in a new folder:

   ```bash
   sudo apt install -y git build-essential autoconf automake libtool pkg-config
   export TRIAL=$PWD REPO=~/triceratops-robot      # REPO: this repository
   git clone -b 1.6.13 --depth 1 https://gitlab.com/etherlab.org/ethercat.git
   git clone https://github.com/WIM-Corporation/plem.git ws/src/plem
   git -C ws/src/plem checkout 445a22d7fa4b1204358dae403b508a227763fd1a      # PLEM 0.12.1
   ```

2. Build the library of the EtherCAT master, half a minute. Not its kernel part:

   ```bash
   cd $TRIAL/ethercat && ./bootstrap
   ./configure --prefix=$TRIAL/etherlab --disable-kernel --with-systemdsystemunitdir=no
   make -C include install && make -C lib install
   ```

3. Get ROS 2 Jazzy and build PLEM, 15 minutes. For real motors, or to try the patch, apply it first:
   `git -C $TRIAL/ws/src/plem apply $REPO/hardware/plem_trial/software/product_code_zero.patch`.

   ```bash
   micromamba create -n plem -f $REPO/hardware/plem_trial/software/environment.yaml
   micromamba activate plem
   export ETHERLAB=$TRIAL/etherlab CMAKE_PREFIX_PATH=$TRIAL/etherlab:$CONDA_PREFIX LD_LIBRARY_PATH=$TRIAL/etherlab/lib
   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST       # keeps ROS 2 on this computer
   cd $TRIAL/ws
   colcon build --cmake-args -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
     -DPython_FIND_VIRTUALENV=ONLY -DPython3_FIND_VIRTUALENV=ONLY
   source install/setup.bash
   ```

   In a new terminal, repeat the lines with `export`, `micromamba activate` and `source`.
4. PLEM's own tests: `colcon test && colcon test-result --verbose`.

**Do not run PLEM's setup wizard** (`setup/rt/setup.sh`) for this. It is for a Jetson, and it changes the computer.

## Try it

All of this runs in `$REPO/hardware/plem_trial/software`.

```bash
python3 -m pytest -rs test_software.py          # with PLEM 6 minutes, on a busy computer 20, without it 15 seconds
plem-drive check ../drives/rmd_x4.yaml          # what PLEM says to the file
./run_simulated.sh ../drives/rmd_x4_x6.yaml csv # both motors on the simulated line. Ctrl-C ends it
python3 stop_times.py ../drives/rmd_x4.yaml cst # what the motor gets at each kind of stop, 5 minutes
```

On a busy computer a test with PLEM can fail with `COMMAND_STALE` or "the release was refused or tripped", as seen here
with eight times more work than the processor could do. PLEM then did not get its millisecond and stopped the simulated
motors, as it should. Repeat the test with nothing else running.

To move the simulated motors, start this in a second terminal while `run_simulated.sh` runs in `csv`:

```bash
python3 turn.py sim_rig_x4_x6 x4=0.5 x6=-0.5    # rad/s, against each other. Ctrl-C ends it
```

It asks for a hand at the red button, which a simulated motor does not need. In front of the bus name stands `sim_`, so
that no program can mix up simulated and real motors. In `cst`, `x4=1` holds 1 N·m. For a move by angle, see
[P5](premises.md#p5-following-error).

After the last message a program may show errors that end in `InvalidHandle`. They come from PLEM's class while it
closes, seen here once in some thirty ends. The motors are off by then.

The recorders, with everything simulated, in three terminals:

```bash
export SIM_DIR=$(mktemp -d); echo $SIM_DIR                  # 1. use the same folder in all three
python3 sim_teensy.py $SIM_DIR                              #    prints a port, for example /dev/pts/5
python3 record_delay.py sim_rig_x4 x4 --teensy /dev/pts/5 -o $SIM_DIR/recording     # 2.
SIM_MISSED=200 ./run_simulated.sh ../drives/rmd_x4.yaml cst                         # 3. when 2 asks for PLEM
```

In place of `record_delay.py`, `record_stop.py sim_rig_x4 x4 cable` with the same options tries a pulled cable:
`touch $SIM_DIR/cut_0` pulls it, `rm $SIM_DIR/cut_0` plugs it in again. With `SIM_MISSED=100` the motor lets go when a
real one's watchdog should, which is in time. With 200 it is too late.

`SIM_MISSED=200` makes the simulated motor patient. The real one is said to give up after 4 missed cycles, and a
computer without a real-time kernel misses more than that when it is busy.

## What a simulated motor can and cannot show

It shows what PLEM reads, decides and sends, down to each word on the line. Its identity, its objects, its units, its
default values, its inertia and its friction are from the maker's papers. How fast its torque comes and goes is assumed.
So are the restart after a fault and what it does when the line is silent, because nobody has published them. The list
is at the top of [`simulated_bus.cpp`](simulated_bus.cpp).

PLEM has two stand-ins of its own, for its tests. Neither behaves like a drive: one writes down the calls to the master,
the other takes the place of PLEM's whole loop, so no drive file gets that far.
