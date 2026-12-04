// Rover motor controller for the Teensy 4.1 (Arduino / Teensyduino core, built with PlatformIO).
//
// Drives the four Rhino 24 V / 60 RPM / 100 W IG52 planetary gear motors of the skid-steer rover through
// four BTS7960 (IBT-2) H-bridge boards and takes its orders from the PC over the USB serial port (ROS 2 node
// rover_control/teensy_bridge, or any serial terminal). The protocol, the arming rules and the drive maths
// are in drive_logic.h; this file only moves bytes and pins.
//
//     pio run                 build
//     pio run -t upload       build and load it onto the Teensy (replaces whatever program is on it)
//
// Wiring (3.3 V logic; the Teensy pins are NOT 5 V tolerant). The pins are those of the rover's wiring, taken
// from the team's Arduino motor driver (4 December 2026):
//     motor         RPWM   LPWM   R_EN   L_EN
//     front left    3      1      2      0
//     rear left     25     29     24     28
//     front right   19     23     18     22
//     rear right    37     14     13     15
// GND of every driver -> Teensy GND. A board drives its motor only while both of its enable inputs are high;
// this program holds them low from its first line until the controller is armed and commanded. Before the
// program runs (power-up, loading new firmware) the pins float: if a board does not pull its enable inputs
// down by itself, fit 10 k pull-downs. Pin 13 is also the on-board LED: it lights while the drivers are on.
#include <Arduino.h>

#include "drive_logic.h"

namespace {

struct MotorPins {
    uint8_t rpwm, lpwm, r_en, l_en;
    bool reversed;      // true for a wheel that turns backwards on a forward command (README, calibration)
};

const MotorPins MOTORS[] = {
    {3, 1, 2, 0, false},        // front left
    {25, 29, 24, 28, false},    // rear left
    {19, 23, 18, 22, false},    // front right
    {37, 14, 13, 15, false},    // rear right
};
const uint8_t LEFT_SIDE[] = {0, 1};     // indices into MOTORS
const uint8_t RIGHT_SIDE[] = {2, 3};

const float PWM_FREQ = 20000.0f;        // Hz: inaudible, and the frequency the team's Arduino driver uses
const int PWM_BITS = 12;
const int PWM_FULL = (1 << PWM_BITS) - 1;
const uint32_t STALL_MS = 250;          // the control loop not running for this long counts as a fault

rover::Controller controller;
rover::LineReader reader;
bool drivers_on = false;
uint32_t last_step = 0;
uint32_t last_telemetry = 0;

// Watches the control loop from a timer interrupt. If the loop stops coming round while the drivers are on,
// the interrupt itself takes the PWM away and switches the boards off.
IntervalTimer guard;
volatile uint32_t loop_seen = 0;        // millis() of the last control step
volatile bool stalled = false;

void all_off() {
    for (const MotorPins& m : MOTORS) {
        analogWrite(m.rpwm, 0);
        analogWrite(m.lpwm, 0);
    }
    for (const MotorPins& m : MOTORS) {
        digitalWriteFast(m.r_en, LOW);
        digitalWriteFast(m.l_en, LOW);
    }
}

void guard_tick() {
    if ((uint32_t)(millis() - loop_seen) > STALL_MS && !stalled) {
        stalled = true;
        all_off();
    }
}

// duty -1 .. 1; positive drives the rover forward. The input being left is switched off first, so the two
// PWM inputs of a board are never driven together.
void set_motor(const MotorPins& m, float duty) {
    int level = (int)(fminf(fabsf(duty), 1.0f) * PWM_FULL + 0.5f);
    uint8_t ahead = m.reversed ? m.lpwm : m.rpwm;
    uint8_t back = m.reversed ? m.rpwm : m.lpwm;
    if (duty >= 0.0f) {
        analogWrite(back, 0);
        analogWrite(ahead, level);
    } else {
        analogWrite(ahead, 0);
        analogWrite(back, level);
    }
}

void set_enables(bool on) {
    for (const MotorPins& m : MOTORS) {
        digitalWriteFast(m.r_en, on ? HIGH : LOW);
        digitalWriteFast(m.l_en, on ? HIGH : LOW);
    }
    drivers_on = on;
}

// Puts the controller's outputs on the pins: boards on before any PWM, PWM away before the boards go off.
void apply() {
    if (controller.drivers_on() && !drivers_on) set_enables(true);
    for (uint8_t i : LEFT_SIDE) set_motor(MOTORS[i], controller.duty_left());
    for (uint8_t i : RIGHT_SIDE) set_motor(MOTORS[i], controller.duty_right());
    if (!controller.drivers_on() && drivers_on) set_enables(false);
}

// Sends a line only if the PC has the port open and there is room for all of it, so that a PC that does not
// read can never hold up the control loop.
void send(const char* text) {
    size_t length = strlen(text);
    if (length == 0 || !Serial || Serial.availableForWrite() < (int)length + 1) return;
    Serial.write(text, length);
    Serial.write('\n');
}

}   // namespace

void setup() {
    for (const MotorPins& m : MOTORS) {                 // boards off first
        pinMode(m.r_en, OUTPUT);
        pinMode(m.l_en, OUTPUT);
        digitalWriteFast(m.r_en, LOW);
        digitalWriteFast(m.l_en, LOW);
    }
    analogWriteResolution(PWM_BITS);
    for (const MotorPins& m : MOTORS) {
        analogWriteFrequency(m.rpwm, PWM_FREQ);
        analogWriteFrequency(m.lpwm, PWM_FREQ);
        analogWrite(m.rpwm, 0);
        analogWrite(m.lpwm, 0);
    }
    Serial.begin(115200);                               // USB: the number is ignored
    last_step = last_telemetry = loop_seen = millis();
    guard.begin(guard_tick, 50000);                     // every 50 ms
}

void loop() {
    uint32_t now = millis();
    char answer[rover::REPLY_MAX];

    if (stalled) {                                      // the guard had to step in: start again disarmed
        noInterrupts();
        stalled = false;
        loop_seen = now;
        interrupts();
        controller.disarm();
        all_off();
        drivers_on = false;
        send("E control loop stalled: motors switched off, disarmed");
    }

    for (int budget = 128; budget > 0 && Serial.available() > 0; --budget) {
        int ch = Serial.read();
        if (ch < 0) break;
        controller.heard(now);
        const char* line = reader.feed((char)ch);
        if (line != nullptr) {
            controller.command(line, now, answer, sizeof(answer));
            send(answer);
            if (!controller.armed()) apply();           // a disarm takes effect at once, not at the next step
        }
    }

    if ((uint32_t)(now - last_step) >= rover::LOOP_MS) {
        uint32_t elapsed = now - last_step;
        last_step = now;
        controller.update(now, (elapsed > 50 ? 50 : elapsed) / 1000.0f);
        apply();
        loop_seen = now;
    }

    if ((uint32_t)(now - last_telemetry) >= rover::TELEMETRY_MS) {
        last_telemetry = now;
        controller.telemetry(now, answer, sizeof(answer));
        send(answer);
    }
}
