# Which computer can run the trial

**Start with an ordinary PC**: Ubuntu 24.04 with its real-time kernel and a network card with the chip Intel I210. For a
first look at a motor, any PC with Ubuntu 24.04 and its own network port will do. PLEM builds on such a processor, which
was tried here. WIM supports one computer only, the Jetson AGX Orin Developer Kit, so on a PC its setup wizard is no
help and a failure may be the PC's. The robot's own Jetson comes last: WIM does not support it, and its network port has
no driver for this work.

Prices and links are in [parts.yaml](../parts.yaml) under `computers`.

| | PC with an I210 card | Jetson Orin Nano Super, the robot's own | Jetson AGX Orin Developer Kit |
| --- | --- | --- | --- |
| WIM says | not on its list | "the drive software is not supported" | supported, with JetPack 7.2.1 |
| Shown here | PLEM builds. 1,548 of its 1,560 tests pass. It runs on a simulated line | nothing | nothing. WIM shows its own runs with two drives |
| Setup wizard | stops at its first step | written for it, has run only on the AGX Orin | does everything |
| Network port | the card, with its own driver | built in: Realtek, only through the Linux network stack | built in: the same way. With an I210 card: its own driver |
| 1 kHz without lost frames | to be measured | not to be expected from the built-in port | with the card, measured by WIM. Not guaranteed with the built-in port |
| By hand | everything below | the wizard may do it. Nobody has shown it | nothing |

Sources: [docs/install.md][install] lines 13 to 17 and 31 to 44 for what WIM says, [README.md](README.md) for what was
tried here. "Own driver" means that the EtherCAT master, IgH 1.6.13, moves the chip itself. Otherwise its frames go
through the Linux network stack (driver `generic`), and WIM saw an occasional lost frame that way.

[install]: https://github.com/WIM-Corporation/plem/blob/445a22d7fa4b1204358dae403b508a227763fd1a/docs/install.md

## Choosing the network port

The master has a driver only for certain chips, and for each chip only for certain kernels. In the source of IgH 1.6.13
(`devices/`):

| Chip | Linux driver | Kernels with an own driver | Under 6.8 |
| --- | --- | --- | --- |
| Intel I210 | `igb` | 5.10, 5.14, 5.15, 6.1, 6.4, **6.8**, 6.12 | yes |
| Intel I225, I226 | `igc` | 5.14, 5.15, 6.1, 6.4, 6.6, **6.8**, 6.12 | yes. WIM has not tested it with PLEM |
| Intel I217 to I219, most office PCs | `e1000e` | up to 6.4, then 6.12 | no |
| Realtek RTL8111 and 8168, many boards, the Orin Nano kit | `r8169`, NVIDIA uses `r8168` | up to 6.4, then 6.12 | no |

Which kernel you have says `uname -r`. JetPack 7.2.1 and Ubuntu's real-time kernel for 24.04 are 6.8. The desktop
installer of 24.04.5 brings 7.0, and for that the master has no own driver at all. This was tried: for the kernels
6.8.0-163 and 6.8.1-1015-realtime of Ubuntu its kernel part compiles with `generic`, `igb` and `igc`, for 7.0.0-56 only
with `generic`. None of it was loaded.

A PC's own port is good enough for a first look, with `generic`: who is on the line, which units, which sign. It is not
good enough for the delay or for lost frames.

## The kernel has to be real-time

Our drives report an error after 4 missed cycles, so after 4 ms (the maker's device description, 0x10F1:2). An ordinary
kernel does not promise that. It was tried on the computer used here, which had no real-time kernel and was busy with
other work: a simulated drive with this setting could be started in one of five tries, and gave up after one second. So
a PC needs what the wizard sets up on a Jetson:

- a kernel with `PREEMPT_RT`. Ubuntu has one for 24.04, free and without an account: the package `ubuntu-realtime`. It
  is of January 2025 and gets no updates there ([Canonical][rt]), so it belongs on a PC or a second disk that serves
  only the trial. Newer builds come with Ubuntu Pro, which is free for personal use but needs an account,
- one processor core for PLEM alone,
- the right to use real-time priority.

[rt]: https://ubuntu.com/blog/enable-real-time-ubuntu

## By hand on a PC

**Not tried.** The steps are those of the wizard (`setup/rt/setup.sh`, lines 1989 to 2460), without the parts for the
Jetson. The computer that was used here kept its kernel and its services as they were.

1. Install Ubuntu 24.04. For a first look through the PC's own port, go on with step 4.
2. Install the real-time kernel and restart. It brings its headers and starts by itself from then on. `uname -r` must
   begin with 6.8 and end with `realtime`.

   ```bash
   sudo add-apt-repository universe && sudo apt install ubuntu-realtime
   ```

3. Keep one core free. On a PC with four cores, add `isolcpus=managed_irq,domain,3 irqaffinity=0-2` to
   `GRUB_CMDLINE_LINUX_DEFAULT` in `/etc/default/grub`, run `sudo update-grub`, restart. Then
   `cat /sys/devices/system/cpu/isolated` says 3.
4. Build and install the EtherCAT master. If Secure Boot is on, Linux refuses modules that you built yourself: turn it
   off in the BIOS. For a first look with kernel 7.0, leave `--enable-igb` out.

   ```bash
   sudo apt install -y git build-essential autoconf automake libtool pkg-config linux-headers-$(uname -r)
   git clone -b 1.6.13 --depth 1 https://gitlab.com/etherlab.org/ethercat.git && cd ethercat
   git rev-parse 1.6.13      # check: 8fd340e5c3dea8120c84256439813b27bf42c13d
   ./bootstrap
   ./configure --prefix=/opt/etherlab --sysconfdir=/etc --enable-generic --enable-igb
   make all modules
   sudo make modules_install install && sudo depmod
   echo /opt/etherlab/lib | sudo tee /etc/ld.so.conf.d/etherlab.conf && sudo ldconfig
   sudo ln -s /opt/etherlab/bin/ethercat /usr/local/bin/ethercat
   ```

5. Say which card it gets. `ip -br link` shows its name and its address. In `/etc/ethercat.conf`:

   ```bash
   MASTER0_DEVICE="aa:bb:cc:dd:ee:ff"     # the card's address
   DEVICE_MODULES="igb"                   # "generic" for a PC's own port
   UPDOWN_INTERFACES="enp1s0"             # the card's name
   ```

   Every other port with an `igb` chip goes too, because the master replaces the driver. So the PC needs another way to
   the network.
6. Keep the network manager away from it. In `/etc/NetworkManager/conf.d/plem-ethercat.conf`:

   ```ini
   [keyfile]
   unmanaged-devices+=mac:aa:bb:cc:dd:ee:ff
   ```

7. Give your user the rights, from the folder of PLEM. Then log out and in again.

   ```bash
   sudo usermod -aG dialout $USER         # the USB port of the rig's Teensy
   sudo groupadd -f realtime && sudo usermod -aG realtime $USER
   sudo cp setup/rt/99-plem-realtime.conf /etc/security/limits.d/
   echo 'KERNEL=="EtherCAT[0-9]*", MODE="0660", GROUP="realtime"' | sudo tee /etc/udev/rules.d/99-ethercat.rules
   ```

8. `sudo systemctl enable --now ethercat`, then `ethercat master`: check "Link: UP" with the motor on. Without point 7
   put `sudo` in front of each `ethercat` command.
9. Install ROS 2 Jazzy and build PLEM as its [install page][install] says in sections 5 and 6. The three changed lines
   that these motors need are in [product_code_zero.patch](product_code_zero.patch). Copy this repository to the PC as
   well, in the version from which the rig's Teensy was flashed. The Teensy refuses a computer with another
   configuration.
10. **Keep ROS 2 on this computer.** Otherwise every ROS 2 program in the same network can find PLEM and move the motor.
    PLEM does not ask who sends a command.

    ```bash
    echo 'export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST' >> ~/.bashrc
    ```

## What the wizard does on a computer that is not a Jetson

- On a PC, menu 1 (the real-time kernel) stops at its first step, because NVIDIA's package list is missing, and changes
  nothing (`setup.sh:438` and `1141-1155`). Menu 3 (the EtherCAT master) stays locked: it wants menu 1 and NVIDIA's
  kernel headers (`setup.sh:334-338` and `2524`).
- Before the menu it asks whether to share data about the computer with WIM, and for an e-mail address. Nothing is sent
  unless somebody answers Yes. Enter skips the address.
- On the Orin Nano's built-in port it would take `generic`: its list of drivers knows `r8169` (`setup.sh:1638-1643`),
  and NVIDIA uses `r8168` there (reports in NVIDIA's forum, see [PLEM_FIT.md](../../triceratops_kickoff/PLEM_FIT.md)).
  With `r8169` its build would stop, because the master has no such driver for kernel 6.8. For 1 kHz the Orin Nano needs
  a card as well, in one of its M.2 slots. We have found nobody who shows that.

## What was and was not shown here

- Shown: PLEM 0.12.1 builds on x86-64 with GCC 15.3 and ROS 2 Jazzy, against the library of IgH 1.6.13. Nothing had to
  be changed for that.
- Shown: the kernel part of the master compiles for Ubuntu's kernels of today, see above.
- Not shown: a loaded kernel module, a real network card, a real-time kernel at work, any Jetson.
