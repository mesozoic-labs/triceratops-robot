# Draft messages: questions for WIM and MyActuator

24 Dec 2026. **Drafts for the owner to send. Nobody has been contacted.** Sources: for WIM, M1 and M2 the
[PLEM trial](../../plem_trial/README.md) and its page on
[what PLEM takes for granted](../../plem_trial/software/premises.md); for M3 and M4 `PARTS_PREMIUM.md` section 8; for M5
the motor rig (D70). `PLEM_FIT.md` section 5.4 has an older and longer list for WIM.

**Why now.** The owner decided on 23 Dec 2026 to plan a small trial of PLEM (D7). Its steps 1 to 3 do not need the
answers. The decision by the end of February 2027 does. Three things stand against PLEM on this robot: it does not
support motors without brakes, WIM supports it only on the Jetson AGX Orin, and it moves at most 8 motors on one line.
M3, M4 and M5 are for the motor rig and the parts list, whatever happens to PLEM.

**How to send.**
- **In this order:** M5 first, because the order for the motor rig waits for it. Then WIM, M1 and M2 in January, so that
  the answers are there in February. M3 and M4 after M5. The answer to M3 (5) is wanted before the first leg is ordered.
- WIM: privately, to the contact who pitched PLEM. PLEM's public repository also has a form for this, "Drive support
  request", but everybody can read what is written there.
- MyActuator: M4 and M5 go to the maker's shop in the US, sales@myactuator.us with a copy to support@myactuator.us
  ([contact page](https://myactuator.us/contact-us), read on 24 Dec 2026; it promises an answer within one or two
  business days). M1, M2 and M3 are technical: support@myactuator.us, or the maker's own support page
  (www.myactuator.com/service-page/technical-support). Each message stands alone and names no project, person or
  organization.
- The T. rex's own questions to the maker are not part of this batch. It stays in simulation until the Triceratops demos
  are over (D6).
- The message to WIM gives the robot's weight as about 20 kg. That is calculated with the legs and the electric parts
  of 27 December 2026. Check the number before you send it.
- Write down the date on which each message was sent, and ask again after two weeks without an answer.

---

## To WIM (one message)

```
Subject: PLEM with motors that have no brakes: a small trial, and seven questions

Hello,

Thank you for telling us about PLEM. Our plans have changed since then. The robot that we build first is a
Triceratops, 60 cm tall and about 20 kg, with twelve MyActuator drives on 48 V: ten RMD-X4-P36-36-E-L and two
RMD-X6-P20-60-E. None of them has a brake. It is to walk slowly, at 0.25 to 0.27 m/s, in public demos in 2028, with our
own controller over CAN. Our T. rex stays in simulation until those demos are over.

Beside the robot we plan a small trial of PLEM on a test rig for our motors: one drive with a free output, the same
drive locked on a load cell, then two drives on one line. No drive carries a load. The rig is designed and not built
yet. We decide by the end of February 2027 whether to go on.

This is what we found with release 0.12.1 (commit 445a22d) on a computer, with no drive connected:
- It builds unchanged on an ordinary x86-64 PC. Of its 1,560 tests 1,548 pass, 11 are skipped and 1 needs the network.
- Drive files for both drives run on a simulated line in csp, csv and cst, after we had taken three checks for product
  code 0 out of our copy.

We did not find the answers to these questions in the repository:

1. Product code 0. MyActuator's device description gives vendor 0x00202008 and product code 0 for all of its drives.
   The file loader, the validation and the bus configuration refuse 0. Would you accept such drives in a release? We
   can send our three changed lines as a pull request.

2. Torque limit. In csv and csp PLEM leaves it to 0x6072 in the drive, and refuses that object in startup_sdo. By the
   maker's papers it starts at 0 in our drives, which stands for the full stall current, and a fault reset puts it back
   to 0. Could the drive file set this limit, so that PLEM writes it at each start and after each reset?

3. Stops without a brake. The reference says that drives without one are not supported. Are you planning a stop that
   holds a robot, or sets it down under power, before the torque goes? Would you advise us to build one on
   DriveLoopConfig::Command? And what do you recommend where PLEM cannot act: a drive drops out, the cable breaks, the
   computer hangs?

4. Twelve drives. Are more than 8 axes on one bus planned, or several buses that share one clock? When do you expect
   that to have run on real drives?

5. Smaller computers. Is support planned for the Jetson Orin Nano Super or the Orin NX, and through which network port?

6. Delay. The benchmark shows how steady the loop is. Have you also measured how long a command takes from a user's
   program to the drive, or to its torque?

7. Working together. What would each of these take, and what would it cost: a Jetson AGX Orin kit on loan, a joint test
   of one of our motors, your 3-day bring-up for one leg with three drives?

If motors without brakes are not where PLEM is going, that answer helps us too.

Best regards,
```

---

## To MyActuator (five messages, each standing alone)

### M1. EtherCAT: identity, counts and firmware (for the PLEM trial)

```
Subject: RMD-X4-P36-36-E-L and RMD-X6-P20-60-E over EtherCAT: identity, position counts, firmware

Hello. I would like to run one RMD-X4-P36-36-E-L and one RMD-X6-P20-60-E on one EtherCAT line. I have read your EtherCAT
control protocol V2.0 and the device description MT-Device_260424.xml. Four points are still open for me:
(1) The description gives product code 0 and serial number 0 for every motor. Is that what the drives you ship today
report? Can they get a product code of their own, so that a master can tell an X4 from an X6?
(2) By the manual one revolution is 131072 increments. Is that one turn of the output, or of the motor before the gear?
What does 0x6064 show after a power-off, if the output was turned meanwhile by less than one turn, and by more?
(3) Which firmware do both drives ship with today, and how do I read its version over EtherCAT? The description gives
5.12 for 0x100A. How do I update to 26042402, and does that change how the drives work over CAN?
(4) The description gives 0x6502 = 0x6025. Are the bits for CSP, CSV and CST left out on purpose?
Thank you.
```

### M2. What the motor does when EtherCAT stops (for the PLEM trial)

```
Subject: RMD-X4-P36-36-E-L and RMD-X6-P20-60-E: what the motor does when EtherCAT stops

Hello. I would like to run the RMD-X4-P36-36-E-L and the RMD-X6-P20-60-E over EtherCAT. They have no brake, so I need to
know how they stop. I did not find this in your EtherCAT control protocol V2.0.
(1) The cable is pulled, or the master stops, while the motor runs in CSV or CST. After how many milliseconds does the
drive react? Does it brake the shaft, let it coast or hold it? Can it start again by itself when the frames come back?
(2) The manual explains 0x605A = 0. Which other values may 0x605A, 0x605C and 0x605E have, and what does the shaft do
with each? The device description gives 0x10 for 0x605C and 0x20 for 0x605E.
(3) The CAN command 0xB3 stores a time limit after which the motor stops without CAN messages. Does it also act while
EtherCAT moves the motor? What does the drive do with a CAN motion command at that time?
Thank you.
```

### M3. The X4-36 above its rated voltage, and its bearing (PARTS_PREMIUM.md section 8, item 14)

*24 Dec 2026: question (5) added. In the simulated stumble the drives' own bearings are the weakest place of every leg
that was calculated, whatever its metal parts look like.*

```
Subject: RMD-X4-P36-36-E-L (V4.1) on a 42-50 V supply: speed, torque and bearing limits

Hello. The RMD-X4-P36-36-E-L is rated at 24 V with a 20-55 V supply range. Reseller listings say that above its
rated voltage the drive must not exceed its rated speed. I am considering running it from a 12-cell lithium
battery, 42-50 V.
(1) Does that rule apply to the V4.1 RMD-X4-P36-36-E-L, and is its rated speed 83 rpm at the output?
(2) At 42 V and at 50 V, what are its continuous and peak torque, and its highest allowed output speed?
(3) Does the drive limit the speed itself above 24 V, or must the controller do it?
(4) Is there a temperature-rise table for this part at 48 V?
(5) Your data sheet allows 1,300 N of radial load on the output. When the machine bumps into something, the output sees
about 2,200 N for a few thousandths of a second. What does that do to the bearing? What are its static and its dynamic
load rating? And what are they for the RMD-X6-P20-60-E?
Thank you.
```

### M4. The X6-80, the X6-60's heat data, and the US store's stock and terms (PARTS_PREMIUM.md section 8, items 3 and 13)

*23 Dec 2026: send M5 first. It covers the first order, one X4 and one X6 for the motor rig (D70). M4 was written for
the 75 cm plan; for the 60 cm robot its question (1) falls away and the whole order is 10 X4 and 2 X6 plus spares.*

*Revised 18 Nov 2026 after the owner's information on duties: items in stock at the Fremont warehouse have cleared
customs; factory-dispatched units pay about 41.5 % in tariffs plus brokerage. Questions (3) and (4) now ask about
dispatch, the X6 variant and the educational discount. The owner has a contact address for MyActuator USA; it is not
recorded here.*

```
Subject: RMD-X6-P30-80-E price and heat data; RMD-X6-P20-60-E heat data; US store prices and lead times

Hello.
(1) RMD-X6-P30-80-E (V4.1): what is its price, and is it in stock? Is 80 N·m its peak or its stall torque? Please
send its temperature-rise table: how much torque does it hold continuously at 0 rpm and at 30 rpm without the
motor passing 100 °C?
(2) RMD-X6-P20-60-E (V4): is there a temperature-rise table for it, like the one published for the
RMD-X6-P20-50-E-L?
(3) I am considering an order of about 11 RMD-X4-P36-36-E-L and 3 RMD-X6 units from myactuator.us. Would they all
ship from your Fremont, California stock, with no duties due on delivery? If any would ship from the factory, can
you quote delivered-duty-paid terms?
(4) The store listing "RMD-X6-P20-60" shows 0.78 kg and 50 N·m. Is the unit shipped the RMD-X6-P20-60-E (V4) or
the RMD-X6-P20-50-E-L (V4.1)?
(5) The store advertises 20 % off for educational and research institutions. What are the conditions?
Thank you.
```

### M5. The first order: one X4 and one X6 for the motor rig (added 23 Dec 2026, send this one first)

The rig is made for the RMD-X6-P20-60-E. By the maker's 3D models the RMD-X6-P20-50-E-L fits the same plates, but it is
a weaker motor, and its results would not count for the robot. Order the X6 only when the answer to (1) is in.

*24 Dec 2026: the shop's own pages were read. They show the
[X4](https://myactuator.us/products/rmd-x-series/rmd-x4-p36-36-e-l) at $269 and the
[X6](https://myactuator.us/products/rmd-x-series/rmd-x6-p20-60) at $428, both "In Stock". Questions (2) and (4) were
changed to fit. The shop also sells an RMD-X4-P36-36 without the L for $321: that is another motor.*

```
Subject: RMD-X4-P36-36-E-L and RMD-X6-P20-60: which version ships, stock, cables and motion mode

Hello. I would like to order one RMD-X4-P36-36-E-L and one RMD-X6-P20-60 from myactuator.us, and more of both later.
Before I have parts made that bolt to them:
(1) The store listing "RMD-X6-P20-60" shows 0.78 kg and 50 N·m. Which unit ships today, the RMD-X6-P20-60-E (V4) or
the RMD-X6-P20-50-E-L (V4.1)? Please send the 2D drawing of the unit that ships.
(2) Your store shows both as in stock. Do they ship from Fremont, California, without duties on delivery, and how many
days does it take?
(3) Which cables come with each drive? I need the power and CAN lead with the XT30(2+2) plug, both EtherCAT cables
(IN and OUT), and one RJ45 adapter plate for each drive: V2.0 for the X4, and V1.0 for the X6 if it is the
RMD-X6-P20-60-E. What do the plates cost?
(4) Moment of inertia of the RMD-X4-P36-36-E-L: your data sheet says 0.82 kg·cm², your store page 0.082 kg·cm². Which
one is right? Is it the rotor alone at the motor shaft, or the whole drive at the output? And which of the two is it for
the 0.66 kg·cm² of the RMD-X6-P20-60-E?
(5) Motion mode over CAN (0x400 + ID, protocol V4.4): what are the exact ranges of position, speed, kp, kd and torque
for these two drives? The manual gives two different ranges for position (12.566 and 12.5 rad), kp (500 and 1000) and
kd (5 and 50).
(6) Which firmware version do these two drives ship with today?
(7) The store advertises 20 % off for educational and research institutions. What are the conditions?
Thank you.
```

---

## What each answer unblocks

| Question | Unblocks |
|---|---|
| WIM 1, M1 (1) | Whether PLEM can run these motors as released or only in our changed copy, and whether it can notice swapped cables |
| WIM 2 | A torque limit without a setting by hand at every start |
| WIM 3, M2 (1), (2) | Whether a robot without brakes can be stopped safely under PLEM. The decision by end Feb 2027 (D7) and step 4 of the trial rest on it |
| WIM 4, 5 | Whether PLEM can move all twelve motors, from a computer that this robot can carry |
| WIM 6 | A number to compare the delay of step 2 with |
| WIM 7 | Whether step 4 is a loan, a joint test or a kit for $3,369 |
| M1 (2) | The counts per turn in the drive files, and whether a leg could have position limits |
| M1 (3) | Whether our drive files fit the motors as they ship, and whether an update means repeating the rig's tests over CAN |
| M1 (4) | Whether PLEM's own approval test can accept these motors |
| M2 (3) | Whether a motor that has run on CAN stops by itself under PLEM |
| M3 | Whether 0.30 m/s is the X4's walking limit on 12S (E1); also the T. rex's X4 swing speeds if it moves to 12S |
| M3 (5) | Whether a stumble wears out the drives at knee and hip pitch. No other metal around them changes that load; a softer sole, slower steps or a longer crank would |
| M4 (1) | Whether an X6-80 can replace the front X8: 0.52 kg lighter per front leg, about 1.0 kg for the pair (parts list, 2.5) |
| M4 (2) | The hind-knee and roll heat check, now judged against the X6-50-L's table as a stand-in |
| M4 (3) | Whether the build lands near $20k: no duty from Fremont stock, about +41.5 % from the factory |
| M4 (4) | Which X6 the model and bench should use (bench question B2) |
| M4 (5) | A possible -$0.85k on the drives |
| M5 (1) | Whether the made parts for the X6 fit, before they are ordered |
| M5 (2), (3), (7) | The price and date of the first order. The adapter plates are for the PLEM trial and cost nothing extra if they come with the drives |
| M5 (4) | Whether the X4's reflected inertia is 0.0106 or 0.1063 kg·m²; the rig measures it either way |
| M5 (5) | The scale of the motion mode; the firmware keeps it locked until the rig has measured it |
| M5 (6) | Whether the maker's documents that we use describe the drives that ship |
