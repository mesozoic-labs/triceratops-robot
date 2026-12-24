// What the emulator rp2350js 2.0.1 does not know of the RP2350. Import this file before the emulator.
import { registerHooks } from 'node:module';

// Pins through two registers: MCRR p0, #what, Rt, Rt2, c0 or c4. RP2350 data sheet, chapter 3.6.1.
globalThis.setPins = (core, first, second) => {
  const [a, b] = [(second >> 12) & 15, first & 15].map((register) => core.regs.r[register]);
  const what = (second >> 4) & 15, base = second & 15 ? 0x30 : 0x10;  // direction or level
  const mask = what < 4 ? a : 1 << a, act = [what & 3 ? '' : 'put', 'toggle', 'set', 'clear'][what & 3];
  const write = (offset, value) => core.chip.sio.writeUint32(base + offset, value >>> 0, core.coreIndex);
  if (what > 7) throw new Error('an instruction for pins that nobody has written yet');
  if (act === 'put' && what < 4) write(0, mask);
  else if (act === 'put') write(b & 1 ? 0x08 : 0x10, mask);
  else if (what < 4 || b & 1) write({ set: 0x08, clear: 0x10, toggle: 0x18 }[act], mask);
};
// Changes in the package's own text: file, old, new
const changes = [
  ['/cortex-m33/coprocessor.js', `if (!isMrcMcr(hw0, hw1))
        return 1; // CDP → NOP`, `if ((hw0 & 0xfff0) === 0xec40) { globalThis.setPins(core, hw0, hw1); return 1; }
    if (!isMrcMcr(hw0, hw1))
        return 1; // CDP → NOP`],
  // A load into the program counter may be the end of an interrupt, and the stack has to be right before
  ['/cortex-m33/execute-thumb32.js', `            case 'w':
                regs.r[rt] = core.readUint32Unaligned(addr);`, `            case 'w':
                if (rt === 15) {
                    const to = core.readUint32Unaligned(addr);
                    if (wbAddr >= 0 && rn !== 15) regs.r[rn] = wbAddr >>> 0;
                    core.bxWritePC(to);
                    return 2;
                }
                regs.r[rt] = core.readUint32Unaligned(addr);`],
  // It takes the smaller and the larger of two numbers, and rounding, for the instruction VSEL
  ['/cortex-m33/execute-fpu.js', 'if ((hw0 & 0xff00) === 0xfe00) {',
   'if ((hw0 & 0xff80) === 0xfe00 && !(hw1 & 0x40)) {'],
];
registerHooks({
  load(url, context, next) {
    const loaded = next(url, context);
    let text = null;
    for (const [file, old, better] of changes) {
      if (!url.endsWith(file)) continue;
      text ??= loaded.source.toString();
      if (!text.includes(old)) throw new Error('this is not rp2350js 2.0.1');
      text = text.replace(old, better);
    }
    return text ? { ...loaded, source: text } : loaded;
  },
});

// Float instructions. ARMv8-M manual, chapter C2.4.
export function addFloats(core) {
  const run = core.executeInstruction.bind(core);
  const f = core.regs.s, bits = new Uint32Array(f.buffer, f.byteOffset, 32);
  const even = (x) => (Math.abs(x % 1) === 0.5 && Math.round(x) % 2 ? Math.round(x) - 1 : Math.round(x));
  const away = (x) => Math.sign(x) * Math.round(Math.abs(x));
  const within = (x, low, high) => Math.min(Math.max(x || 0, low), high);

  // Does what the two halves a, b of an instruction say and returns its cycles. 0: not one of these.
  function float(a, b) {
    if (a === 0xf3af) return 1;  // NOP.W
    if (((b >> 8) & 15) !== 10) return 0;
    const d = ((b >> 12) << 1) | ((a >> 6) & 1), n = ((a & 15) << 1) | ((b >> 7) & 1);
    const m = ((b & 15) << 1) | ((b >> 5) & 1);
    if ((a & 0xffa0) === 0xed20) {  // VLDMDB, VSTMDB
      const count = b & 255, from = (core.regs.r[a & 15] - 4 * count) >>> 0;
      for (let i = 0; i < count; i++) {
        if (a & 16) bits[d + i] = core.chip.readUint32(from + 4 * i);
        else core.chip.writeUint32(from + 4 * i, bits[d + i]);
      }
      core.regs.r[a & 15] = from;
      return 2;
    }
    const second = (b >> 6) & 1, sign = second ? -1 : 1;
    if (a >> 8 === 0xee && !(b & 0x10)) {
      switch ((a >> 4) & 11) {
        case 0: f[d] = f[d] + sign * Math.fround(f[n] * f[m]); return 3;   // VMLA, VMLS
        case 1: f[d] = -f[d] + sign * Math.fround(f[n] * f[m]); return 3;  // VNMLS, VNMLA
        case 2: f[d] = sign * (f[n] * f[m]); return 1;                     // VMUL, VNMUL
        case 9: f[d] = -f[d] + sign * (f[n] * f[m]); return 3;             // VFNMS, VFNMA
        case 10: f[d] = f[d] + sign * (f[n] * f[m]); return 3;             // VFMA, VFMS
        case 11: if ((a & 10) === 10 && second) return fixed(a, b, d);
      }
    }
    if (a >> 8 === 0xfe) {
      const rounding = [away, even, Math.ceil, Math.floor][a & 3];
      if ((a & 0xb0) === 0x80) {  // VMAXNM, VMINNM
        f[d] = second ? Math.min(f[n], f[m]) : Math.max(f[n], f[m]);
      } else if ((a & 0xbc) === 0xb8 && second) {  // VRINTA, N, P, M
        f[d] = rounding(f[m]);
      } else if ((a & 0xbc) === 0xbc && second) {  // VCVTA, N, P, M
        bits[d] = b & 0x80 ? within(rounding(f[m]), -(2 ** 31), 2 ** 31 - 1) : within(rounding(f[m]), 0, 2 ** 32 - 1);
      } else {
        return 0;
      }
      return 1;
    }
    return 0;
  }

  // VCVT between a float and a number with bits after the point
  function fixed(a, b, d) {
    const size = b & 0x80 ? 32 : 16, top = 2 ** size, unsigned = a & 1;
    const scale = 2 ** (size - (((b & 15) << 1) | ((b >> 5) & 1)));
    if (a & 4) {
      bits[d] = unsigned ? within(Math.trunc(f[d] * scale), 0, top - 1)
                         : within(Math.trunc(f[d] * scale), -top / 2, top / 2 - 1);
    } else {
      const x = bits[d] % top;
      f[d] = (unsigned || x < top / 2 ? x : x - top) / scale;
    }
    return 1;
  }

  core.executeInstruction = () => {
    try {
      return run();
    } catch (error) {
      const found = /\(0x([0-9a-f]+) 0x([0-9a-f]+)\)$/.exec(error.message);
      const cycles = found ? float(parseInt(found[1], 16), parseInt(found[2], 16)) : 0;
      if (!cycles) throw error;
      return cycles;
    }
  };
}

// The analog inputs take turns. The package cuts the number of the next one with the wrong mask and stays at the first.
export function mendTurns(adc) {
  Object.defineProperty(adc, 'activeChannel', {
    get() { return (this.cs >> 12) & 7; },
    set(channel) { this.cs = (this.cs & ~(7 << 12)) | ((channel & 7) << 12); },
  });
}
