// Everything around the controller, on its real pins: servos on their wires, two displays, the touch chip.

const HIGH = 1;
const BAUD = [9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000];

function crc16(bytes) {
  let crc = 0;
  for (const byte of bytes) {
    crc ^= byte << 8;
    for (let i = 0; i < 8; i++) crc = crc & 0x8000 ? ((crc << 1) ^ 0x8005) & 0xffff : (crc << 1) & 0xffff;
  }
  return crc;
}

// A servo as in the maker's manual: it obeys, turns toward its goal, and pushes against a stop with a current.
class Servo {
  constructor({ id, model, volts, low, high, at }) {
    Object.assign(this, { id, volts, low, high, steps: at, goals: 0, moved: 0 });
    this.memory = Buffer.alloc(256);
    this.memory.writeUInt16LE(model, 0);
    const delivered = [[7, id], [8, 3], [9, 250], [11, 3], [31, 80], [64, 0], [68, 2], [146, 30]];
    for (const [where, value] of delivered) this.memory[where] = value;
    this.memory.writeUInt16LE(885, 36);
    this.memory.writeUInt16LE(1750, 38);
    this.memory.writeInt32LE(400, 44);
    this.permanent = Buffer.from(this.memory);
  }

  power(on) {
    this.on = on && !this.dead;
    if (on) {
      this.permanent.copy(this.memory, 0, 0, 64);
      this.memory.fill(0, 64, 146);
      this.memory.writeUInt16LE(885, 100);
      this.memory.writeUInt16LE(this.memory.readUInt16LE(38), 102);
      this.memory[68] = 2;
      this.awake = 0;
      this.run(0);
    }
  }

  write(at, data) {
    if (at < 64 && this.memory[64]) return 7;  // permanent memory is locked while it holds
    data.copy(this.memory, at);
    if (at < 64) data.copy(this.permanent, at);
    if (at <= 116 && at + data.length >= 120) this.goals++;
    if (at === 64 && data[0]) this.memory.writeInt32LE(Math.round(this.steps), 116);
    return 0;
  }

  run(seconds) {
    const m = this.memory, goal = m.readInt32LE(116), before = this.steps, most = m.readUInt16LE(100);
    let current = 0;
    this.awake = (this.awake ?? 0) + seconds;
    if (m[64]) {
      const far = goal - this.steps, fastest = 4000 * seconds;
      this.steps += Math.min(Math.max(far * Math.min(30 * seconds, 1), -fastest), fastest);
      current = Math.min(Math.max(3 * (goal - this.steps), -m.readUInt16LE(102)), m.readUInt16LE(102));
    }
    this.steps = Math.min(Math.max(this.steps, this.low), this.high);
    this.moved += Math.abs(this.steps - before);
    m.writeUInt16LE(Math.floor(1000 * this.awake) % 32768, 120);
    m.writeInt16LE(Math.round(Math.min(Math.max(4 * current, -most), most)), 124);
    m.writeInt16LE(Math.round(current), 126);
    m.writeInt32LE(seconds ? Math.round((this.steps - before) / seconds / 4096 * 60 / 0.229) : 0, 128);
    m.writeInt32LE(Math.round(this.steps), 132);
    m.writeUInt16LE(Math.round(this.volts() * 10), 144);
  }

  answer(error, data) {
    // Where FF FF FD stands inside, another FD follows. So nobody takes it for the start of a packet
    const body = Buffer.from(Buffer.from([0x55, error, ...data]).toString('latin1')
      .replaceAll('\xff\xff\xfd', '\xff\xff\xfd\xfd'), 'latin1');
    const packet = Buffer.concat([Buffer.from([0xff, 0xff, 0xfd, 0, this.id, 0, 0]), body, Buffer.alloc(2)]);
    packet.writeUInt16LE(body.length + 2, 5);
    packet.writeUInt16LE(crc16(packet.subarray(0, -2)), packet.length - 2);
    return packet;
  }
}

// One data wire with its servos, seen from the controller: a pin that sends, one that says who may send, one that
// hears.
export class Wire {
  constructor(chip, { send, direction, hear }, servos) {
    this.chip = chip;
    this.servos = servos.map((s) => new Servo(s));
    this.hearing = chip.gpio[hear];
    this.hearing.setInputValue(true);
    this.edges = [];
    this.packet = Buffer.alloc(0);
    this.instructions = 0;
    this.slower = 0;  // bytes at a slower speed: the head looks for a servo out of the box, which these are not
    this.errors = [];
    this.answers = [];  // [cycle, level]
    this.driving = false;
    chip.gpio[direction].addListener((state) => { this.driving = state === HIGH; });
    chip.gpio[send].addListener((state) => {
      if (state > HIGH || (state === HIGH && !this.edges.length)) return;  // not switched on yet, or at rest
      if (!this.driving) this.errors.push('it sends while the servos may speak');
      if (this.answers.length) this.errors.push('it speaks while a servo answers');
      this.edges.push([chip.cycles, state]);
    });
  }

  bit() { return this.chip.clkSys / BAUD[this.servos[0].memory[8]]; }

  // Call it often: reads whole bytes from the edges and puts the answers on the wire
  step() {
    const now = this.chip.cycles;
    while (this.answers.length && this.answers[0][0] <= now) this.hearing.setInputValue(this.answers.shift()[1] === 1);
    while (this.edges.length && now > this.edges[0][0] + 9.6 * this.bit()) {
      const start = this.edges[0][0];
      let byte = 0, level = 0, next = 1, whole = true;
      for (let i = 0; i <= 8; i++) {
        const at = start + (i + 1.5) * this.bit();
        while (next < this.edges.length && this.edges[next][0] <= at) level = this.edges[next++][1];
        if (i < 8) byte |= level << i;
        else whole = level === 1;
      }
      if (!whole && !byte) this.slower++;
      else if (!whole) this.errors.push('a byte without its stop bit');
      const end = start + 9.5 * this.bit();
      while (this.edges.length && (this.edges[0][0] <= end || this.edges[0][1])) this.edges.shift();
      this.hear(byte);
    }
  }

  hear(byte) {
    this.packet = Buffer.concat([this.packet, Buffer.from([byte])]);
    const start = this.packet.indexOf(Buffer.from([0xff, 0xff, 0xfd, 0]));
    if (start > 0) this.packet = this.packet.subarray(start);
    if (start < 0 || this.packet.length < 7) return;
    const size = this.packet.readUInt16LE(5) + 7;
    if (this.packet.length < size) return;
    const packet = this.packet.subarray(0, size);
    this.packet = Buffer.alloc(0);
    if (packet.readUInt16LE(size - 2) !== crc16(packet.subarray(0, -2))) {
      this.errors.push('a wrong check sum');
      return;
    }
    this.instructions++;
    const data = packet.toString('latin1', 8, size - 2).replaceAll('\xff\xff\xfd\xfd', '\xff\xff\xfd');
    this.obey(packet[4], packet[7], Buffer.from(data, 'latin1'));
  }

  obey(id, instruction, data) {
    let answers = [];
    const alive = this.servos.filter((s) => s.on), one = alive.filter((s) => s.id === id);
    if (instruction === 1) {
      answers = (id === 0xfe ? alive : one).map((s) => s.answer(0, Buffer.from([s.memory[0], s.memory[1], 46])));
    } else if (instruction === 2) {
      const at = data.readUInt16LE(0);
      answers = one.map((s) => s.answer(0, s.memory.subarray(at, at + data.readUInt16LE(2))));
    } else if (instruction === 3) {
      for (const s of id === 0xfe ? alive : one) {
        const error = s.write(data.readUInt16LE(0), data.subarray(2));
        if (id !== 0xfe && s.memory[68] === 2) answers.push(s.answer(error, Buffer.alloc(0)));
      }
    } else if (instruction === 0x82) {
      const at = data.readUInt16LE(0), size = data.readUInt16LE(2);
      for (const asked of data.subarray(4)) {
        for (const s of alive) if (s.id === asked) answers.push(s.answer(0, s.memory.subarray(at, at + size)));
      }
    } else if (instruction === 0x83) {
      const at = data.readUInt16LE(0), size = data.readUInt16LE(2);
      for (let i = 4; i < data.length; i += size + 1) {
        for (const s of alive) if (s.id === data[i]) s.write(at, data.subarray(i + 1, i + 1 + size));
      }
    } else if (instruction !== 8) {
      this.errors.push(`an instruction that no servo knows: ${instruction}`);
    }
    const bit = this.bit();
    let at = this.chip.cycles + 20e-6 * this.chip.clkSys;  // as fast as a servo may be
    for (const answer of answers) {
      for (const byte of answer) {
        const levels = [0, ...Array.from({ length: 8 }, (_, i) => (byte >> i) & 1), 1];
        levels.forEach((level, i) => this.answers.push([at + i * bit, level]));
        at += 10 * bit;
      }
      at += 20e-6 * this.chip.clkSys;
    }
  }
}

// A round display with a GC9A01. It keeps the picture that the controller has written into it.
export class Display {
  constructor(chip, spi, { data, select }) {
    this.picture = new Uint16Array(240 * 240);
    this.finished = [];  // cycles at which a picture was complete
    this.errors = [];
    this.commands = 0;
    let command = 0, arguments_ = [], window = [0, 239, 0, 239], x = 0, y = 0;
    const done = chip.clock.createAlarm(() => spi.completeTransmit(0));
    spi.onTransmit = (value) => {
      const wide = spi.dataBits === 16;
      if (chip.gpio[select].value !== 0) this.errors.push('data without its chip select');
      if (chip.gpio[data].value !== HIGH) {
        command = value;
        arguments_ = [];
        this.commands++;
        if (command === 0x2c) [x, , y] = window;
      } else if (command === 0x2c) {
        if (!wide) this.errors.push('a dot of 8 bits');
        this.picture[y * 240 + x] = value;
        if (++x > window[1]) {
          x = window[0];
          if (++y > window[3]) {
            y = window[2];
            this.finished.push(chip.cycles);
          }
        }
      } else {
        arguments_.push(value);
        const pair = () => [arguments_[0] << 8 | arguments_[1], arguments_[2] << 8 | arguments_[3]];
        if (arguments_.length === 4 && command === 0x2a) window.splice(0, 2, ...pair());
        if (arguments_.length === 4 && command === 0x2b) window.splice(2, 2, ...pair());
      }
      done.schedule(1e9 * spi.dataBits / spi.clockFrequency);
    };
    this.clock = () => spi.clockFrequency;
  }
}

// The touch chip AT42QT1070. near[pad]: how much smaller a hand makes the value of a pad.
export class TouchChip {
  constructor(bus) {
    this.memory = Buffer.alloc(256);
    this.memory[0] = 0x2e;
    this.near = [0, 0, 0, 0, 0];
    let at = -1;
    bus.onStart = () => bus.completeStart();
    bus.onStop = () => bus.completeStop();
    bus.onConnect = (address, mode) => {
      if (mode === 0) at = -1;
      bus.completeConnect(address === 0x1b);
    };
    bus.onWriteByte = (value) => {
      if (at < 0) at = value;
      else this.memory[at++] = value;
      bus.completeWrite(true);
    };
    bus.onReadByte = () => {
      const usual = 750, low = at & 1;
      let value = this.memory[at];
      if (at >= 4 && at < 14) value = (usual - this.near[(at - 4) >> 1]) >> (low ? 0 : 8);
      if (at >= 18 && at < 28) value = usual >> (low ? 0 : 8);
      at++;
      bus.completeRead(value & 255);
    };
  }
}

// The flash memory, while the controller's boot program talks to it with single commands. In between it is read like
// any other memory, and that part belongs to the package. Times: usual ones of such a memory.
export class FlashMemory {
  constructor(chip) {
    this.errors = [];
    this.erased = [];
    this.written = [];
    // Its pins. The boot program looks there whether somebody has called the writing off
    const pins = chip.peripherals[0x40030], kept = {};
    pins.readUint32 = (offset) => kept[offset] ?? 0;
    pins.writeUint32 = (offset, value) => { kept[offset] = value; };
    const qmi = chip.peripherals[0x400d0], read = qmi.readUint32.bind(qmi), write = qmi.writeUint32.bind(qmi);
    const open = 1, selected = 4, theirs = 0xffc000fd;  // bits of the control register that the program sets
    let control = 0x01800000, bytes = [], answers = [], allowed = false, busyUntil = 0;
    const place = () => (bytes[1] << 16 | bytes[2] << 8 | bytes[3]) & (chip.flash.length - 1);
    const answer = (n) => {
      if (bytes[0] === 0x05 && n > 0) return (chip.cycles < busyUntil ? 1 : 0) | (allowed ? 2 : 0);
      if (bytes[0] === 0x9f && n > 0) return [0xef, 0x70, 0x16][n - 1] ?? 0;
      return 0;
    };
    const done = () => {  // the chip select goes up: now it does what it was told
      const command = bytes[0], erases = { 0x20: 4096, 0xd8: 65536 }[command];
      if (command === 0x06) allowed = true;
      if (erases || command === 0x02) {
        if (!allowed || chip.cycles < busyUntil) this.errors.push('a write to the flash that it was not ready for');
        const at = place();
        if (erases) {
          chip.flash.fill(0xff, at & -erases, (at & -erases) + erases);
          this.erased.push([at, erases]);
        } else {
          bytes.slice(4).forEach((byte, i) => { chip.flash[(at & -256) | ((at + i) & 255)] &= byte; });
          this.written.push([at, bytes.length - 4]);
        }
        allowed = false;
        busyUntil = chip.cycles + (erases ? 0.05 : 0.0007) * chip.clkSys;
      }
      bytes = [];
    };
    qmi.readUint32 = (offset) => {
      if (offset === 0) return (control | 1 << 11 | (answers.length ? 0 : 1 << 16)) >>> 0;
      return offset === 8 ? answers.shift() ?? 0 : read(offset);
    };
    qmi.writeUint32 = (offset, value) => {
      if (offset === 0) {
        const before = control;
        control = (value & theirs) >>> 0;
        if (before & selected && !(control & selected)) done();
        if ((before ^ control) & open) this.guard(chip, Boolean(control & open));
      } else if (offset === 4) {
        // One byte or two, the lower one first. The boot program writes the first ones before it selects the memory
        bytes.push(value & 255, ...(value & 1 << 18 ? [value >> 8 & 255] : []));
        if (!(value & 1 << 20)) answers.push(answer(bytes.length - 1));
      } else {
        write(offset, value);
      }
    };
  }

  // Whoever reads the memory in the usual way while it takes commands gets nonsense. A program must not do that.
  guard(chip, on) {
    for (const name of ['readUint8', 'readUint16', 'readUint32']) {
      if (!on) {
        delete chip[name];
        continue;
      }
      const usual = Object.getPrototypeOf(chip)[name].bind(chip);
      chip[name] = (address) => {
        if (address >>> 28 === 1) this.errors.push(`core ${chip.currentCore} reads ${address.toString(16)} meanwhile`);
        return usual(address);
      };
    }
  }
}
