// Runs the ready file for the controller without a controller: emulator, servos on their wires, displays, touch chip.
//
//   node run.mjs PACKAGE FILE.uf2 PLAN.json FOLDER
//
// PACKAGE is the folder of the npm package rp2350js 2.0.1. The plan says which servos there are and what happens when.
// It writes into FOLDER what the head told the computer, the last pictures of both eyes, and what was measured.
// If the plan names a file as `memory`, the head finds there what it saved in the run before.
import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { pathToFileURL } from 'node:url';

import { hurry } from './faster.mjs';
import { addFloats, mendTurns } from './missing.mjs';
import { Display, FlashMemory, TouchChip, Wire } from './outside.mjs';

const [packageFolder, file, planFile, folder] = process.argv.slice(2);
const load = (path) => import(pathToFileURL(`${packageFolder}/dist/esm/${path}`).href);
const { RP2350, USBCDC } = await load('index.js');
const { ConsoleLogger } = await load('utils/logging.js');
const { bootrom_rp2350_A2: bootrom } = await load('bootroms/bootrom-rp2350-a2.js');
const plan = JSON.parse(readFileSync(planFile, 'utf8'));
const pin = plan.pins;

const chip = new RP2350({ coreArch: 'arm' });
chip.logger = new ConsoleLogger(3, false);
chip.loadBootrom(bootrom);
chip.loadFirmware(file);
const saved = chip.flash.subarray(4 * 2 ** 20 - 3 * 4096, 4 * 2 ** 20 - 4096);  // pico/memory.cpp keeps it there
if (plan.memory && existsSync(plan.memory)) saved.set(readFileSync(plan.memory));
chip.core.forEach(addFloats);
mendTurns(chip.adc);
chip.clkSys = chip.clkPeri = 150e6;  // what the program sets the clocks to. The package takes 125 MHz for granted
const ms = () => chip.cycles / chip.clkSys * 1000;

// Rails: the desk supply behind START and STOP, and the switch on the head board
let rail = false, stand = true, servosOn = 0, noise = 0;
const volts12 = () => (rail ? plan.volts12 ?? 12.1 : 0), volts5 = () => (servosOn > 15 ? 5.03 : 0);
const fed = (wire) => wire.servos.map((servo) => ({ ...servo, volts: wire.small ? volts5 : volts12 }));
const wires = plan.wires.map((wire) => new Wire(chip, wire, fed(wire)));
const servos = wires.flatMap((w) => w.servos);
hurry(chip, wires);
const analog = [() => 2040 + (Math.random() - 0.5) * (12 + noise), () => volts12() / 5.7 / 3.3 * 4096,
                () => volts5() / 2 / 3.3 * 4096, () => 4.7 / 3 / 3.3 * 4096];
let input = 0;
const reading = () => Math.min(Math.max(Math.round(analog[input]()), 0), 4095);  // it does not wrap around
const converted = chip.clock.createAlarm(() => chip.adc.completeADCRead(reading(), false));
chip.adc.onADCRead = (channel) => { input = channel; converted.schedule(2000); };
chip.gpio[pin.set].setInputValue(true);
chip.gpio[pin.where].setInputValue(false);
const where = () => chip.gpio[pin.where].setInputValue(!stand || chip.gpio[pin.where_pull].value === 1);
chip.gpio[pin.where_pull].addListener(where);

const eyes = [new Display(chip, chip.spi[0], pin.left_eye), new Display(chip, chip.spi[1], pin.right_eye)];
const touch = new TouchChip(chip.i2c[0]), flash = new FlashMemory(chip);
const usb = new USBCDC(chip.usbCtrl), told = [];
usb.onSerialData = (data) => told.push([Math.round(ms() * 10) / 10, Buffer.from(data).toString('base64')]);

const switchedOn = [];
chip.gpio[pin.servo_on].addListener((state) => switchedOn.push([Math.round(ms() * 10) / 10, state === 1]));
const what = {
  start: () => { rail = true; },
  stop: () => { rail = false; },
  touch: ({ pad, much }) => { touch.near[pad] = much; },
  noise: ({ much }) => { noise = much; },
  tell: ({ data }) => { for (const byte of Buffer.from(data, 'base64')) usb.sendSerialByte(byte); },
  mute: ({ id }) => { const servo = servos.find((s) => s.id === id); servo.on = false; servo.dead = true; },
  picture: ({ name }) => eyes.forEach((eye, i) =>  // the high byte first, as the display gets it
    writeFileSync(`${folder}/${name}_${i}.rgb565`, Buffer.from(eye.picture.slice().buffer).swap16())),
};

const events = [...plan.events].sort((a, b) => a.at - b.at);
let next = 0;
while (ms() < plan.ms) {
  chip.step();
  for (const wire of wires) wire.step();
  if (ms() < next) continue;
  next += 1;
  while (events.length && events[0].at <= ms()) { const event = events.shift(); what[event.do](event); }
  const on = rail && switchedOn.length > 0 && switchedOn.at(-1)[1];
  servosOn = on ? servosOn + 1 : 0;
  for (const servo of servos) {
    if ((servosOn > 15) !== Boolean(servo.fed)) servo.power(servo.fed = servosOn > 15);
    if (servo.on) servo.run(0.001);
  }
}

if (plan.memory) writeFileSync(plan.memory, saved);
writeFileSync(`${folder}/told.json`, JSON.stringify(told));
writeFileSync(`${folder}/result.json`, JSON.stringify({
  switched_on: switchedOn,
  wires: wires.map((w) => ({ instructions: w.instructions, slower: w.slower, errors: [...new Set(w.errors)] })),
  servos: servos.map((s) => ({ id: s.id, goals: s.goals, moved: Math.round(s.moved), torque: s.memory[64],
                               steps: Math.round(s.steps) })),
  eyes: eyes.map((e) => ({ pictures: e.finished.length, first: e.finished[0] / chip.clkSys * 1000,
                           last: e.finished.at(-1) / chip.clkSys * 1000, clock: e.clock(),
                           errors: [...new Set(e.errors)] })),
  flash: { erased: flash.erased, written: flash.written, errors: [...new Set(flash.errors)] },
}, null, 1));
