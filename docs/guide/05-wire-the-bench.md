# 5. Wire the bench

**Status, December 2026: designed, calculated and simulated. Not approved for purchase, not bought, not built.** You
need this chapter only for the **full bench** of [chapter 4](04-build-the-bench.md). The project starts with the
smaller motor rig, which has its own wiring.

**What you will have at the end:** a drive under the hood with 48 V and CAN, an emergency stop and a guard switch that
cut the power at once, and every stop tested ten times.

![Block diagram of the bench with its electronics box](images/wiring/blocks-bench.svg)

The bench and the leg use the same electronics box. [Chapter 12](12-wire-the-leg.md) builds it, and this chapter says
only what is different for the bench.

**Time:** 4 days for the box, 3 hours for the rest (estimated). **Parts:** the lists `box`, `boards` and `bench` in
[`electrical/bill.yaml`](../../electrical/bill.yaml).

## What is different

| | Leg | Bench |
| --- | --- | --- |
| Delay of the stop relay KS | 1.5 s | **0 s: a stop cuts the power at once** |
| Second stop switch S1 | a second emergency stop | the guard switch of the hood, `D4NS-1BF` |
| Profile on the computer | `leg` | `bench` |
| Leads to the drives | step 23 | step 22, below |

## Safety

The [rules](../../electrical/README.md#rules-for-everyone-who-works-on-it) and the safety notes of chapter 12 apply
here too. In addition:

- **A drive gets power only with the hood closed.** Never hold the guard switch closed with a spare key or a
  screwdriver.
- **Before you lift the hood:** press the emergency stop, wait until BUS LIVE is dark, and read less than 5 V on the
  bus.

## 1. The box

1. Do parts A to D of [chapter 12](12-wire-the-leg.md) with these changes:
   - A6: set the delay of the stop relay to **0 s**. No power on it while you turn the switches.
   - Part C: the box stands beside the bench, at most 0.8 m from the plug of the nearer drive.
   - Step 19: the first cable goes to the emergency stop on the right of the bench. The second one goes to the guard
     switch on the left, with its two opening contacts 11-12 and 21-22. This switch takes a gland Pg 13.5, not M20.
   - Step 20: wire 105 goes to the earth screw on the left side member of the bench, with its ring lug between the two
     toothed washers.
   - Step 21: thermistor 1 is on the drive and 2 on its plate already, and their cables are marked. Number 3 goes on
     the plate of the load drive, number 4 hangs free in the air.
2. In rows C30 to C32, "open the second stop switch" means: lift the hood.

**Right when** all rows of part D have the right values.

## 2. The leads to the drives

![Step 22](images/wiring/step-22.svg)

<!-- table: cables-bench -->
| Cable | What it is | Made from |
| --- | --- | --- |
| C06 | Bench power lead A | two 16 AWG silicone wires in a braided sleeve |
| C07 | Bench power lead B | two 16 AWG silicone wires in a braided sleeve |
| C08 | Bench CAN lead | bought cable with a molded M12 plug, cut into 1.4 m and 0.5 m |
<!-- end -->

<!-- table: step-22 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 501 | P1: + | P11: VCC | 16 AWG red | 1200 mm | P1: solder, P11: solder |
| 502 | P1: - | P11: GND | 16 AWG black | 1200 mm | P1: solder, P11: solder |
| 503 | P2: + | P12: VCC | 16 AWG red | 1500 mm | P2: solder, P12: solder |
| 504 | P2: - | P12: GND | 16 AWG black | 1500 mm | P2: solder, P12: solder |
| 505 | P3: 4 | P11: CANH | C08, white | 1400 mm | P3: molded, P11: solder |
| 506 | P3: 5 | P11: CANL | C08, blue | 1400 mm | P3: molded, P11: solder |
| 507 | P11: CANH | P12: CANH | C08, white | 500 mm | P11: solder, P12: solder |
| 508 | P11: CANL | P12: CANL | C08, blue | 500 mm | P11: solder, P12: solder |
| 509 | P12: CANH | R9: 1 | leg of R9 |  |  |
| 510 | P12: CANL | R9: 2 | leg of R9 |  |  |
<!-- end -->

1. **Compare the plug first.** Make sure that your plug fits the drive before you solder three of them: [what to
   measure](../../electrical/can.md#the-plug-on-the-drives).

   ![Which contact is which](images/wiring/plugs.svg)

2. Solder the plugs as in part F2 of chapter 12. In plug P11 two white wires meet in CANH and two blue ones in CANL.
3. P12 gets the end resistor R9 between CANH and CANL.
4. Pull a braided sleeve over each power lead. A cable tie 15 mm behind each plug takes the pull.
5. Measure the CAN line:

<!-- table: cold-bench -->
| Test | Do first | One probe on | Other probe on, one after the other | Right | If not, look at |
| --- | --- | --- | --- | --- | --- |
| B1 | Plug in the CAN lead C08. No drive on it | X3: 4 | X3: 5 | 57 to 63 Ω | R9 in the plug P12, step 22 |
<!-- end -->

**With one drive on the bench** the CAN lead stays as it is. P12 hangs free with its resistor. Put its cap on and tie
it up.

## 3. First power without drives

Do part E of [chapter 12](12-wire-the-leg.md#part-e-first-power-without-drives) with the profile `bench`. Two things
are different:

- **The contactors open at once,** less than 0.1 s after a stop. If you can hear a delay, the stop relay is not set to
  0 s.
- The second stop switch is the guard switch: lift the hood ten times with power on.

**If the power stays on with the hood open,** pull both mains plugs. The key does not reach the switch, or the wires
304, 305, 311 and 312 are on the wrong contacts.

## 4. The first drive

1. Supply off, BUS LIVE dark, less than 5 V on the bus. Hood off.
2. Plug P1 into OUT-A and P3 into the CAN socket. OUT-B stays closed, and no drive is plugged in.
3. Lay P11 outside the hood and close the hood. Supply on, limit 1 A, START. Red probe on VCC, black on GND of P11:
   **+47 to +48.5 V.** Minus means that the plug is wired the wrong way round.
4. Press the emergency stop, supply off, wait, measure less than 5 V.
5. Measure on the drive: more than 100 kΩ from its housing to VCC, and no short circuit from VCC to GND.
6. Plug P11 into the drive. Cover the drive's second, empty plug. Close the hood.
7. Supply on, START. The computer finds one drive. It makes no sound and does not move.
8. Press the emergency stop. Then lift the hood once with power on. Both times the power goes off at once.
9. Set the current limit to **15 A**. Check once more: 48.0 V, protection 52 V.

## Check before you go on

| Check | Pass |
| --- | --- |
| All rows of the tables C, V and B | written down and inside their limits |
| Emergency stop and hood, ten times each | power off at once, no restart by itself |
| START without a profile | nothing happens |
| Heartbeat held at 5 V, program of the Teensy stopped, over-voltage | as in part E of chapter 12 |
| CAN line, power off, drive plugged in | 57 to 63 Ω |
| Free plug of the drive | covered |
| Supply | 48.0 V, limit 15 A, protection 52 V |

Go on with [chapter 6](06-set-up-the-computer.md).
