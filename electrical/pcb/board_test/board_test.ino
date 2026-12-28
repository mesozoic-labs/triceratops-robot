// Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
// SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
// SPDX-License-Identifier: CERN-OHL-P-2.0

// Tests the controller board TR-E-101 with its Teensy 4.1, on the workbench. electrical/pcb/README.md says when.
//
// Open this file in the Arduino IDE with Teensyduino. Choose the board "Teensy 4.1" and the USB type "Serial", upload,
// open the serial monitor and send one letter. After a start everything is off.
//
// DANGER: this program allows power without looking at anything. Never let it run in the box while the 48 V supply is
// on.

#include <FlexCAN_T4.h>
#include <SPI.h>
#include <Wire.h>

#include "pins.h"

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can0;
FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can1;
FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16> can2;

IntervalTimer beat;
bool beating, permit, servo, red, green, watching;
int fan;                         // percent
int still;                       // level at which the heartbeat was left

const char MENU[] = R"(
  i  shows all inputs once a second, again: stops
  b  heartbeat on, again: it stands still, once high and once low in turn
  p  permit on or off
  s  servo power allowed or held
  r  red lamp, g  green lamp, f  fan at 20, 60 and 100 percent
  1  light 1, 2  light 2: eight lights in red, green, blue, then off
  x  looks for shorts between the free pins
  w  looks for sensors on both I2C sockets
  c  CAN: sends on each line and listens on the other two
  a  load-cell amplifier
  0  everything off
)";

void result(bool good, const char* what) { Serial.printf("%s %s\n", good ? "PASS" : "FAIL", what); }

void tick() { digitalWriteFast(pin::HB, !digitalReadFast(pin::HB)); }

// Brings every output into the state that the variables name. The servo pin floats while the servos are held: R177 on
// the board does it then, as it does while no program runs.
void set() {
  if (!beating) {
    beat.end();
    digitalWriteFast(pin::HB, still);
  }
  digitalWriteFast(pin::PERMIT, permit);
  pinMode(pin::SERVO_HOLD, servo ? OUTPUT : INPUT);
  if (servo) digitalWriteFast(pin::SERVO_HOLD, LOW);
  digitalWriteFast(pin::LAMP_R, red);
  digitalWriteFast(pin::LAMP_G, green);
  analogWrite(pin::FAN, fan * 256 / 100);
}

void off() {
  beating = permit = servo = red = green = watching = false;
  still = fan = 0;
  set();
}

float volts(int from) { return analogRead(from) * 3.3F / 4096; }

void inputs() {
  Serial.printf("STOP %s  FB %s", digitalRead(pin::STOP) ? "open: stop asked" : "24 V",
                digitalRead(pin::FB) ? "open" : "24 V: contactors closed");
  Serial.printf("  VBUS pin %.2f V = %.1f V", volts(pin::VBUS), volts(pin::VBUS) * DIVIDER);
  Serial.printf("  IBUS pin %.2f V", volts(pin::IBUS));
  for (int n : pin::T) {
    const float v = volts(n);
    if (v > 3.2F) Serial.print("  T open");
    else Serial.printf("  T %.0f ohm", PULL_UP * v / (3.3F - v));
  }
  Serial.print("  free pins at 0 V:");
  for (int n : pin::FREE) {
    pinMode(n, INPUT_PULLUP);
    delayMicroseconds(20);
    if (!digitalRead(n)) Serial.printf(" %d", n);
  }
  Serial.println();
}

// Every free pin has to follow its own pull-up and pull-down, and no other pin may follow it.
void shorts() {
  bool good = true;
  for (int mode : {INPUT_PULLUP, INPUT_PULLDOWN}) {
    const int rest = mode == INPUT_PULLUP;
    bool stuck[42] = {};
    for (int n : pin::FREE) pinMode(n, mode);
    delay(2);
    for (int n : pin::FREE) {
      stuck[n] = digitalRead(n) != rest;
      if (stuck[n]) good = false, Serial.printf("pin %d is joined with %s\n", n, rest ? "0 V" : "3.3 V or 5 V");
    }
    for (int n : pin::FREE) {
      if (stuck[n]) continue;
      pinMode(n, OUTPUT);
      digitalWrite(n, !rest);
      delay(2);
      for (int other : pin::FREE)
        if (other > n && !stuck[other] && digitalRead(other) != rest)
          good = false, Serial.printf("pin %d is joined with pin %d\n", n, other);
      pinMode(n, mode);
      delay(2);
    }
  }
  result(good, "no short between the free pins");
}

// Lights of the kind WS2812B: 24 bits for each, green first, 1.25 us for a bit.
void light(int to, uint32_t color) {
  const uint32_t bit = F_CPU_ACTUAL / 800000, shortly = bit * 3 / 10, longer = bit * 6 / 10;
  noInterrupts();
  uint32_t begun = ARM_DWT_CYCCNT;
  for (int n = 0; n < 8 * 24; n++) {
    const bool one = color >> (23 - n % 24) & 1;
    digitalWrite(to, HIGH);
    while (ARM_DWT_CYCCNT - begun < (one ? longer : shortly)) {}
    digitalWrite(to, LOW);
    while (ARM_DWT_CYCCNT - begun < bit) {}
    begun += bit;
  }
  interrupts();
  delayMicroseconds(300);
}

void lights(int to) {
  for (uint32_t color : {0x001000, 0x100000, 0x000010, 0x000000}) {
    light(to, color);
    delay(700);
  }
  Serial.println("red, green, blue, off: did you see it?");
}

void sensors(TwoWire& wire, const char* name) {
  int found = 0;
  wire.begin();
  wire.setClock(100000);
  for (int address = 8; address < 120; address++) {
    wire.beginTransmission(address);
    if (wire.endTransmission() == 0) found++, Serial.printf("%s: a sensor answers at address 0x%02X\n", name, address);
  }
  result(found, name);
}

// Whether a line has heard this message. Older ones may still wait there.
template <class Can>
bool heard_it(Can& can, const CAN_message_t& sent) {
  CAN_message_t got;
  while (can.readFIFO(got))
    if (got.id == sent.id && got.len == sent.len && !memcmp(got.buf, sent.buf, sent.len)) return true;
  return false;
}

template <class From, class A, class B>
void line(From& from, A& a, B& b, const char* name) {
  constexpr int FRAMES = 200;
  int heard[2] = {};
  for (int n = 0; n < FRAMES; n++) {
    CAN_message_t m;
    m.id = 0x100 + n;
    m.len = 8;
    for (int k = 0; k < 8; k++) m.buf[k] = n * 37 + k;
    from.write(m);
    delayMicroseconds(400);      // one message takes 0.13 ms
    heard[0] += heard_it(a, m);
    heard[1] += heard_it(b, m);
  }
  Serial.printf("%s: %d messages sent, the other two lines heard %d and %d\n", name, FRAMES, heard[0], heard[1]);
  result(heard[0] == FRAMES && heard[1] == FRAMES, name);
}

template <class Can>
void start(Can& can) {
  can.begin();
  can.setBaudRate(CAN_BITS);
  can.enableFIFO();
}

void can_lines() {
  start(can0), start(can1), start(can2);
  line(can0, can1, can2, "CAN0 to the others");
  line(can1, can0, can2, "CAN1 to the others");
  line(can2, can0, can1, "CAN2 to the others");
}

// Writes four numbers into the ADS1220 and reads them back.
void amplifier() {
  const uint8_t wanted[] = {0x0E, 0x04, 0x10, 0x00};
  uint8_t got[4];
  pinMode(pin::CS, OUTPUT);
  SPI.begin();
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  auto select = [](bool on) { digitalWrite(pin::CS, !on), delayMicroseconds(2); };
  select(true), SPI.transfer(0x06), select(false);       // starts anew
  delay(1);
  select(true), SPI.transfer(0x43);                      // writes four registers
  for (uint8_t v : wanted) SPI.transfer(v);
  select(false);
  select(true), SPI.transfer(0x23);                      // reads them
  for (uint8_t& v : got) v = SPI.transfer(0);
  select(false);
  SPI.endTransaction();
  Serial.printf("read back %02X %02X %02X %02X\n", got[0], got[1], got[2], got[3]);
  result(!memcmp(wanted, got, 4), "load-cell amplifier");
}

void setup() {
  for (int n : {pin::HB, pin::PERMIT, pin::LAMP_R, pin::LAMP_G, pin::FAN, pin::LIGHT_1, pin::LIGHT_2}) {
    digitalWrite(n, LOW);
    pinMode(n, OUTPUT);
  }
  pinMode(pin::STOP, INPUT);     // R103 and R104 on the board pull these two up
  pinMode(pin::FB, INPUT);
  analogReadResolution(12);
  analogReadAveraging(16);
  analogWriteFrequency(pin::FAN, 25000);
  off();
}

void loop() {
  static bool open;
  static uint32_t last;
  if (!Serial) {                 // nobody listens any more
    if (open) off();
    open = false;
    return;
  }
  if (!open) Serial.printf("Test of the controller board TR-E-101, revision %s\n%s", REVISION, MENU);
  open = true;
  if (watching && millis() - last > 1000) last = millis(), inputs();
  const int key = Serial.read();
  switch (key) {
    case 'i': watching = !watching; return;
    case 'b':
      if (beating) still = !still;
      beating = !beating;
      if (beating) beat.begin(tick, 1000000 / LOOP_HZ);
      break;
    case 'p': permit = !permit; break;
    case 's': servo = !servo; break;
    case 'r': red = !red; break;
    case 'g': green = !green; break;
    case 'f': fan = fan == 0 ? 20 : fan == 20 ? 60 : fan == 60 ? 100 : 0; break;
    case '1': lights(pin::LIGHT_1); return;
    case '2': lights(pin::LIGHT_2); return;
    case 'x': shorts(); return;
    case 'w': sensors(Wire, "IMU socket"), sensors(Wire1, "TOUCH socket"); return;
    case 'c': can_lines(); return;
    case 'a': amplifier(); return;
    case '0': off(); break;
    default: return;             // the end of a line, or nothing
  }
  set();
  Serial.printf("heartbeat %s  permit %s  servos %s  red %s  green %s  fan %d %%\n",
                beating ? "on" : still ? "stands still, high" : "stands still, low", permit ? "on" : "off",
                servo ? "allowed" : "held", red ? "on" : "off", green ? "on" : "off", fan);
}
