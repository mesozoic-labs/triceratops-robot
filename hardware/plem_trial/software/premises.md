# What PLEM takes for granted, and whether our drives keep to it

PLEM sets itself up from a drive file. The file says what the drive's numbers mean, but it cannot check them. This page
lists what must be true, what the maker of the drives says about it, and which test settles it. The drive files point
here: `[P7]` in [rmd_x4.yaml](../drives/rmd_x4.yaml) is P7 below.

No drive has been connected yet. Everything here was read or tried on a simulated line.

**Result: three things do not fit.** PLEM 0.12.1 refuses the number with which these drives report themselves (P10), it
does not limit their torque in two of its three modes (P12), and it supports only drives with a brake (P13). The most
important open question is what a drive does when the computer falls silent (P7). Nobody has written it down.

| Read as | |
| --- | --- |
| `reader.cpp:380` | line 380 of that file in PLEM 0.12.1, [commit 445a22d](https://github.com/WIM-Corporation/plem/tree/445a22d7fa4b1204358dae403b508a227763fd1a) |
| reference | [docs/cia402-drive-model.md](https://github.com/WIM-Corporation/plem/blob/445a22d7fa4b1204358dae403b508a227763fd1a/docs/cia402-drive-model.md) of the same release |
| manual | the maker's "EtherCAT control protocol V2.0", April 2026 |
| description | the maker's file MT-Device_260424.xml, which tells an EtherCAT master what the drive offers. For firmware 26042402 |
| maker's program | the maker's own example for the same EtherCAT master, "MyActuator_IGH(3) 260620", with logs of September 2025 |
| object | a numbered value inside the drive, for example 0x6064, its position. `ethercat upload -p 0 -t int32 0x6064 0` reads it |
| `ethercat` | the command of the EtherCAT master. It works while PLEM is off, and most of it while PLEM runs. If your user has no rights to it yet, put `sudo` in front |
| `turn.py` | [our program](turn.py) that turns the motors which a running PLEM holds, and says what PLEM reads |

## In which order to find out

| | Do this | It settles |
| --- | --- | --- |
| 1 | Power on, PLEM off. `ethercat slaves -v`, `ethercat pdos` | P10, P14 |
| 2 | Read 0x6502, 0x6075, 0x6072, 0x605A to 0x605E, 0x6065, 0x6084, 0x6085, 0x10F1:2, 0x100A | P2, P5, P12, P15, P16 |
| 3 | Read 0x6064. Red button, voltmeter dark, OUTPUT off. Turn the output by hand a quarter turn, along a mark. Power on, read again | P1, P3 |
| 4 | Free shaft, `csv`, 0.02 rad/s first, then 0.2: does it reach operation, release, turn, how fast, and which way? | P1, P4, P6, P8, P9 |
| 5 | The same at 0.5 rad/s: pull the network cable, kill PLEM, freeze it. [stops.md](stops.md) says what to look for | P7, P13, P17 |
| 6 | Output locked on the load cell, 0x6072 set first, `cst`: 1 and 2 N·m, both ways | P2, P12 |
| 7 | Output locked, 0x6072 set first, `csp`: a slow move that cannot happen | P5, P11 |

## What does not fit

### P10. Identity: PLEM refuses product code 0

- **PLEM** refuses a file with product code 0 in three places: `plem_drive/src/loader/reader.cpp:380`,
  `plem_drive/src/models/validation.cpp:33` and `configuration.hpp:597` in `plem_fieldbus`. The reference says so in
  line 164. The number in the file must also be the one that the drive reports (`master.cpp:358-370`).
- **The maker** gives vendor 0x00202008 and product code 0 for every motor, in the description and in its own program.
  In the logs of that program drives with this pair exchanged data, so real drives reported 0.
- **What follows.** The released PLEM cannot start these drives. Another number in the file does not help. Never write a
  number into the drive's memory: nobody has said what that breaks. [product_code_zero.patch](product_code_zero.patch)
  changes the three lines in a copy of PLEM. It is ours, and WIM has not seen it.
- The drives report no serial number and no difference between an X4 and an X6. So **PLEM cannot notice swapped
  cables**, and an approval does not belong to one drive. A serial number of 0 "says nothing" to it (`master.cpp:767`).
- **Test:** `ethercat slaves -v` shows vendor, product code and serial number. If the product code is not 0, copy it.

### P12. Nothing limits the torque in `csv` and `csp`

- **PLEM** never writes object 0x6072, the largest torque: it is not among the values it sends
  (`servo/device.cpp:53-66`), and it refuses the object in the start-up list (`value_gate.hpp:49-50`). A torque limit is
  a key for `cst` only, where PLEM limits its own command.
- **The maker:** 0x6072 is the limit of the speed loop, in thousandths of the rated current. "When MaxTorque = 0, it
  reverts to the stall current limit." After a power-on or a reset it is back at its default. The description gives 0.
- **What follows.** A blocked shaft gets up to the stall torque in `csv` and `csp`: 36 N·m from an X4, 50 or 60 N·m from
  an X6. Set the limit by hand after each power-on **and after each reset**, before the release. `-p` is the place in
  the line, from 0:

  ```
  ethercat download -p 0 -t uint16 0x6072 0 273     # X4: 3 N·m
  ethercat download -p 1 -t uint16 0x6072 0 250     # X6-P20-60-E, second in the line: 5 N·m
  ```

  The drive files let PLEM compare the value at each start, and it warns if it is something else. The warning also
  describes how to store it for good. Do not do that: the limit would still be there when the motor is back on CAN.
- **Test:** output locked, limit at 91, which is 1 N·m for an X4. Then `csv` at 0.1 rad/s against the arm, where PLEM
  itself limits nothing: the load cell must stay below 1.2 N·m.

### P13. A drive without a brake is not supported

- **PLEM:** "no brake is not supported, and nothing detects one [...] Do not use such a drive" (reference, line 565).
  Every stop ends with a disabled drive, and the brake is meant to hold the load from then on.
- **These motors** have none. After every stop the shaft is free.
- **What follows.** In this trial no motor carries a weight or an arm that can fall. [stops.md](stops.md) goes through
  every kind of stop.

### P16. PLEM's own approval test would refuse them too

- **PLEM** tests a new file on the drive before it approves it. It reads object 0x6502, the modes that the drive says it
  has, and stops the test if the bit for `csp`, `csv` or `cst` is missing (`plem/drive/cli/bench.py:344-354`).
- **The maker's** description gives 0x6502 = 0x6025: these three bits are not set, although the manual describes the
  modes.
- **What follows.** Without an approval `plem drive run` needs `--unapproved`. That is PLEM's own switch for tests on a
  bench. It only skips the check for an approval: limits and stops stay the same.
- **Test:** `ethercat upload -p 0 -t uint32 0x6502 0`.

## What is open

### P7. The drive must stop by itself when the computer falls silent

- **PLEM** relies on a watchdog in the drive and refuses a file that does not switch it on (`value_gate.hpp:308-318`).
  It sets no time for it (`servo/device.cpp:166`). "That this watchdog stops the drive when the master dies is a
  premise, not measured" (reference, line 580).
- **The maker's** manual has no word about it. The description switches the watchdog on without a time, which means the
  chip's own 100 ms. It also gives 4 as the number of missed cycles after which the drive reports an error (0x10F1:2).
  In the maker's logs the drives leave operation 3 to 4 ms after the program has let go. **What the shaft does then is
  not in the logs.**
- **Test:** free shaft at 0.5 rad/s, then with 1 N·m on the load cell: pull the cable, kill PLEM, freeze it. How long
  does the torque last? [record_stop.py](record_stop.py) measures that. Does the shaft brake or coast? Does anything
  start when the cable is back? Nothing may.

### P17. Our own firmware leaves a time limit in the drive

- The Teensy of the motor rig writes "stop after 50 ms without a CAN command" into the drive's permanent memory (command
  0xB3, `firmware/core/src/controller.cpp`). Nobody has written whether that also counts under EtherCAT.
- If it does, a motor that has been on the rig stops by itself or does not start, however well PLEM runs.
- **Test:** with a motor that has run over CAN: does it keep turning in `csv` with the CAN wires off?

### P1. Counts per turn

- **PLEM** multiplies: `encoder_resolution` × `gear_ratio` must be the counts of 0x6064 for one turn of the **output**
  (reference, line 262). "A wrong value still loads" (line 245).
- **The maker:** 131072 counts are "1 revolution" (0x6065). It does not say of which shaft. The formulas for speed and
  acceleration multiply by the gear ratio to get at the motor, so the counts seem to belong to the output (our reading).
- **In the files:** 131072 and 1. If the counts belong to the motor, `gear_ratio` is 36 for the X4 and 19.612 for the
  X6-P20-60-E, and `motor_rated_torque_nm` has to be divided by it.
- **Test:** a quarter turn by hand, with the power off, is 32768 counts, or 36 (19.6) times as many. That only counts if
  the drive knows its angle after a power-off (P3). Certain is the speed: at 0.2 rad/s one turn takes 31 s. If the files
  are wrong here, the shaft turns 36 times slower than asked, not faster.
- **The unit of the speed** is increments per second by the manual. If a drive counted something else, PLEM would not
  notice, because it reads 0x606C in the same unit as it writes 0x60FF. So the very first turn is at 0.02 rad/s, and a
  person looks whether the shaft creeps.

### P2. Unit of the torque

- **PLEM:** one count is a thousandth of `motor_rated_torque_nm` (reference, line 256). It compares that with object
  0x6076. These drives do not have it, so nothing is compared (line 259).
- **The maker:** the count is a thousandth of the rated **current** (0x6075, in mA). The torque for one ampere is only
  in the data sheets: 1.8 N·m for the X4, 2.1 for the X6-P20-60-E, 1.8 for the X6-P20-50-E-L.
- **In the files:** rated current times torque per ampere: 10.98 and 19.95 N·m. An X6-P20-50-E-L needs 17.1.
- **Test:** 0x6075 is 6100 on the X4 and 9500 on the X6. Then 1 and 2 N·m against the load cell. The rig finds the same
  factor over CAN; both must agree.

### P3. Position after a power-off

- **PLEM** has no homing. "The encoder is absolute" (reference, line 586), else position limits guard the wrong range.
- **The maker** builds in two encoders, but does not say what 0x6064 shows after a power-off, or after more than one
  turn while off.
- **In the files** there are no position limits (`position: null`), because the shaft has no end stops. So the trial on
  the rig does not depend on it. A leg does.
- **Test:** the quarter turn of P1 answers it for less than a turn. Then the same with one and a half turns.

### P4. Sign

- **PLEM** turns the sign round with `flip` (reference, line 225). **The maker's** EtherCAT manual does not say which
  way is plus.
- **Test:** +0.2 rad/s in `csv`, and the same over CAN. Both must turn the same way, and a positive torque must push
  that way.

### P5. Following error

- **PLEM** does not act on it (reference, line 557). **The maker:** after 10 ms outside the window "an alarm is
  triggered". The default window is a whole turn.
- **In the files:** 0.35 rad.
- **Test:** output locked, 0x6072 at 273, and PLEM in `csp`. The move asks for 1 rad at 0.1 rad/s, which the arm does
  not allow:

  ```bash
  python3 drive_file.py ../drives/rmd_x4.yaml --mode csp -o /tmp/x4_csp.yaml
  plem-drive run /tmp/x4_csp.yaml --unapproved          # then, in a second terminal, the move
  ```

  ```bash
  python3 -c 'from plem.drive import Bus
  with Bus("rig_x4", timeout=30) as bus:
      bus.reset(); bus.release()
      bus.move_to({"x4": bus.positions["x4"] + 1.0}, velocity_scale=0.05)'
  ```

  After about 3.5 s the drive must report a fault and let go, and PLEM must stop. Wait 10 s: nothing may push again. If
  the force is still there after 5 s, press the red button. The command itself ends half a minute later, with an error
  that names the stop.

### P6. Mode display

- **PLEM** releases a drive only when the drive shows the wanted mode in 0x6061 (reference, line 268).
- **The maker:** it shows 0 after a fault. Whether it shows the mode before the first release is not said.
- **Test:** if PLEM refuses the release with `MODES_OF_OPERATION_MISMATCH` and a display of 0, write
  `mode_display_timing: post_enable`.

### P9. The common clock

- **PLEM:** "`dc_sync0` rests on one drive model" (reference, line 917), which is not ours.
- **The maker:** the description and the maker's program use the clock (0x300) and a pulse 0.4 ms after the cycle
  begins. In its logs "Slave did not sync after 5000 ms" is common.
- **In the files:** the same. PLEM's own frame leaves about 12 µs after the cycle begins (measured by WIM on its
  drives), so 0.4 ms is late enough.
- **Test:** how long does it take until PLEM says "every slave in OP"? If never: `sync_mode: drive_default`, without
  `dc`.

### P11. A fault reset restarts the drive

- **PLEM** sends the reset bit only to a drive that reports a fault (`servo/device.cpp:205-222` and `448-460`). Its
  Python class then waits until no fault and no stop is left (`plem/drive/bus.py:456-480`). Neither knows that a drive
  may leave the line for a while.
- **The maker:** the reset is a "system reset", and "all runtime parameters will be restored to default values".
- **What follows.** PLEM loses the drive, stops the whole line and needs a second reset when the drive is back. The
  EtherCAT master should write the start-up values again. That is documented and not measured (reference, line 679).
  **The torque limit that was set by hand is gone (P12).** So `turn.py` does not start while a drive reports a fault:
  switch its power off, then set the limit again.
- Tried on the simulated line, where the drive takes one second to restart: the first reset was refused after 30 s, the
  second one worked, and the motor could be released again. A file `fault_0` in `$SIM_DIR` makes such a fault.
- PLEM goes on sending a drive in fault the word for "work" and, by torque, its last torque. By the standard the drive
  ignores both.
- **Test:** the fault of P5. Then this, a second time if it fails:

  ```bash
  python3 -c 'from plem.drive import Bus
  bus = Bus("rig_x4", timeout=30)
  try: bus.reset()
  finally: bus.close()'
  ```

  Read 0x6065 and 0x6072: is the first one 7301 again, and the second one 0? Set the limit before anything turns.

### P14. The list of values in each frame

- **PLEM** writes our own list into the drive when the file declares one (`servo/device.cpp:124-170`).
- **The maker:** the list can be changed with firmware 26042402. Older firmware has a fixed one, in which 0x6072 is
  included, and there PLEM would send it as 0 all the time: no limit (P12).
- **Test:** 0x100A is the firmware version. If the kernel's log says "Slave does not support changing the PDO mapping!",
  write `pdo_mapping: scanned`, or have the maker's tool update the firmware.

### P15. How the drive brakes when it is switched off

- **PLEM** leaves it to the drive (reference, line 546): objects 0x605A, 0x605C, 0x605E, 0x6084 and 0x6085. WIM warns:
  "With slow factory values, an axis stopped at speed keeps turning for a long time" ([getting-started.md][started],
  line 477).
- **The maker** explains only one value: 0x605A = 0 brakes at 0x6085, then switches off. The defaults of 0x605C and
  0x605E are 0x10 and 0x20, which the standard does not have. They look like 1 and 2 with a digit slipped (our reading).
- **In the files:** 0x605A = 0, and 20 rad/s² in 0x6084 and 0x6085. 0x605C and 0x605E are only compared.
- **Test:** free shaft at 0.5 rad/s, let the commands stay away: does it brake or coast?

[started]: https://github.com/WIM-Corporation/plem/blob/445a22d7fa4b1204358dae403b508a227763fd1a/docs/getting-started.md

## What fits

- **P8. Cycle time.** PLEM allows 0.2 to 1 ms (reference, line 862), the drive 0.25 ms or more (0x1C32:5). The files use
  1 ms, like the maker's program. **Test:** ten minutes in `csv` at 0.5 rad/s, on the computer that is meant for it.
  PLEM must not stop, and `ethercat master` must not show more "Lost frames" than before.
