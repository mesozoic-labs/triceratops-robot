// Leaves out what changes nothing, so that the emulator needs half of the time: a processor that does nothing but ask
// for the time, and the programmable pins while all of them wait. With and without it the head did the same at the same
// time, to 0.1 ms.
export function hurry(chip, wires) {
  const timer = chip.peripherals[0x400b0], read = timer.readUint32.bind(timer);
  const asked = [0, 0], last = [0, 0];  // how often each processor asked for the time in a row, and when
  timer.readUint32 = (offset) => {
    const who = chip.currentCore, now = chip.core[who].cycles;
    asked[who] = now - last[who] < 80 ? asked[who] + 1 : 0;
    last[who] = now;
    return read(offset);
  };

  let busy = [];
  const works = (pio) => !pio.stopped && pio.machines.some((m) => m.enabled && !m.waiting);
  const turn = (who) => {
    const core = chip.core[who];
    chip.currentCore = who;
    if (asked[who] < 4) return core.executeInstruction();
    // It waits. Up to 1 µs may pass at once, but only 0.08 µs while something is on a data wire
    const cycles = busy.length || wires.some((wire) => wire.answers.length) ? 12 : 150;
    asked[who] = 2;
    core.cycles += cycles;
    last[who] += cycles;
    return cycles;
  };
  chip.step = () => {
    const cycles = turn(0);
    while (chip.core[1].cycles < chip.core[0].cycles) turn(1);
    busy = chip.pio.filter(works);
    for (let i = 0; busy.length && i < cycles; i++) busy.forEach((pio) => pio.step());
    chip.clock.tick(cycles * 1e9 / chip.clkSys);
  };
}
