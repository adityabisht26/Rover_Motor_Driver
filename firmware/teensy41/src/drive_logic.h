// Rover motor controller: everything that does not touch a pin. Plain C++, no Arduino headers, so the same
// code runs on the Teensy 4.1 (src/main.cpp) and on a PC (host_test/), where it is tested.
//
// Serial protocol: ASCII lines ending in "\n"
//   PC -> Teensy    A 1 | A 0                        arm | disarm. Disarmed (the state after power-up) the
//                                                    motors cannot be driven. Disarming cuts them at once.
//                   V <linear m/s> <angular rad/s>   drive; the firmware mixes it into left / right
//                   M <left> <right>                 motor command per side, -1 .. 1 of full speed (bench tests)
//                   S                                stop (ramps down; stays armed)
//                   H <number>                       heartbeat of the PC; answered at once with "P <number>"
//                   ?                                report the settings
//   Teensy -> PC    T <state> <v> <w> <left %> <right %> <uptime ms> <last H number>
//                     <target left %> <target right %> <command age ms>
//                                                    10 x per second, always: this is the Teensy's heartbeat.
//                                                    state: DISARMED, ARMED (ready, standing) or RUN
//                                                    v, w: what is being driven now, after the ramps
//                                                    left, right: PWM on each side now
//                                                    target: the PWM the last command asks of each side;
//                                                    the output reaches it when the ramps have caught up
//                                                    command age: time since the last valid V / M line
//                                                    arrived, -1 before the first one
//                   P <number>                       the answer to "H <number>": the PC times the round trip
//                   I key=value ...                  settings (in answer to "?")
//                   E <text>                         a line that was not understood, or a refused request
//
// Safety built in
//   * after power-up or a reset the controller is disarmed: no line except "A 1" can make a motor turn
//   * "A 1" is refused while a drive command other than zero is arriving (a held key must not start the rover)
//   * armed: no valid V / M line for COMMAND_TIMEOUT_MS -> the motors ramp to zero, then the drivers go off
//   * nothing at all from the PC for LINK_TIMEOUT_MS -> disarmed; it takes a new "A 1" to drive again
//   * every speed change is ramped, and a reversal passes through zero first
// This does not replace an emergency stop switch in the motor supply.
#pragma once

#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ROVER_FIRMWARE_VERSION "2.1"

namespace rover {

// ============================================================================== tuning
// Rover geometry and drive train. Keep in step with drive.yaml, which the ROS package rover_control reads;
// the ROS bridge compares vmax and track with that file and warns when they differ.
constexpr float WHEEL_RADIUS = 0.130f;      // m
constexpr float MOTOR_RPM = 60.0f;          // wheel speed at 24 V and 100 % PWM (no load)
constexpr float TRACK_EFFECTIVE = 2.31f;    // m. Skid steer: yaw rate = (v_right - v_left) / TRACK_EFFECTIVE.
//                                             Geometric track 0.768 m x skid factor 3.0; calibrate with the
//                                             spin test in the README.
constexpr float PI_F = 3.14159265358979f;
constexpr float MAX_LINEAR = MOTOR_RPM / 60.0f * 2.0f * PI_F * WHEEL_RADIUS;    // 0.817 m/s
constexpr float MAX_ANGULAR = 2.0f * MAX_LINEAR / TRACK_EFFECTIVE;              // 0.707 rad/s, spin on the spot

// Ramps. Slowing down is quicker than speeding up so that "stop" feels immediate.
constexpr float LINEAR_ACCEL = 1.0f;        // m/s^2
constexpr float LINEAR_DECEL = 2.0f;        // m/s^2
constexpr float ANGULAR_ACCEL = 1.5f;       // rad/s^2
constexpr float ANGULAR_DECEL = 3.0f;       // rad/s^2

// Motors
constexpr float MIN_DUTY = 0.08f;           // PWM fraction at which the loaded rover just starts to roll
constexpr float MAX_DUTY = 1.00f;           // full speed; lower it (e.g. 0.3) for the first tests
constexpr float LEFT_TRIM = 1.00f;          // if the rover drifts to one side when driving straight,
constexpr float RIGHT_TRIM = 1.00f;         // lower the trim of the faster side (0.9 .. 1.0)

// Timing
constexpr uint32_t COMMAND_TIMEOUT_MS = 500;    // armed: stop when no drive command came for this long
constexpr uint32_t LINK_TIMEOUT_MS = 2000;      // disarm when the PC has been silent for this long
constexpr uint32_t LOOP_MS = 10;                // control period (100 Hz)
constexpr uint32_t TELEMETRY_MS = 100;          // heartbeat / status period (10 Hz)
constexpr uint32_t COMMAND_AGE_MAX_MS = 99999;  // the age of the last command is not counted beyond this
constexpr size_t LINE_MAX = 48;                 // longest command line that is accepted
constexpr size_t REPLY_MAX = 160;               // room for the longest line the firmware sends

// ============================================================================== drive maths
struct Twist {
    float v;        // m/s
    float w;        // rad/s
};

struct Sides {
    float left;     // fraction of full motor speed, -1 .. 1
    float right;
};

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

// Nearest (v, w) the motors can deliver. Turning has priority: the yaw rate is kept and the forward speed
// gives way, so the rover holds the commanded curve instead of running wide.
inline Twist limit_twist(float v, float w) {
    w = clampf(w, -MAX_ANGULAR, MAX_ANGULAR);
    float room = MAX_LINEAR - fabsf(w) * TRACK_EFFECTIVE / 2.0f;
    if (room < 0.0f) room = 0.0f;
    return {clampf(v, -room, room), w};
}

// Differential-drive mixing: twist -> (left, right) as a fraction of full motor speed.
inline Sides mix(Twist t) {
    float half = t.w * TRACK_EFFECTIVE / 2.0f;
    return {(t.v - half) / MAX_LINEAR, (t.v + half) / MAX_LINEAR};
}

// Inverse of mix().
inline Twist unmix(float left, float right) {
    return {(left + right) / 2.0f * MAX_LINEAR, (right - left) * MAX_LINEAR / TRACK_EFFECTIVE};
}

// One step from value towards target: `up` per second while speeding up, `down` while slowing. A reversal
// first comes to a stop at exactly zero, then accelerates the other way.
inline float ramp(float value, float target, float up, float down, float dt) {
    bool slowing = value * target < 0.0f || fabsf(target) < fabsf(value);
    float step = (slowing ? down : up) * dt;
    if (fabsf(target - value) <= step) return target;
    float next = value + (target > value ? step : -step);
    return next * value < 0.0f ? 0.0f : next;
}

// Speed fraction -1 .. 1 -> signed PWM fraction, skipping the dead band where the motor only hums.
inline float duty_for(float speed) {
    float size = fabsf(speed);
    if (size > 1.0f) size = 1.0f;
    if (size < 0.02f) return 0.0f;              // below 2 % of full speed: stand still, do not hunt
    size = MIN_DUTY + (MAX_DUTY - MIN_DUTY) * size;
    return speed > 0.0f ? size : -size;
}

// ============================================================================== text helpers
// Appends formatted text to a line at position `at` and returns the new length. Never writes past `size`.
__attribute__((format(printf, 4, 5)))
inline size_t append(char* out, size_t size, size_t at, const char* format, ...) {
    if (size == 0 || at >= size - 1) return at;
    va_list args;
    va_start(args, format);
    int n = vsnprintf(out + at, size - at, format, args);
    va_end(args);
    if (n < 0) return at;
    return at + (size_t)n < size ? at + (size_t)n : size - 1;
}

// Appends a number with three decimals without relying on printf's float support (not every C library on
// a microcontroller has it).
inline size_t put_fixed3(char* out, size_t size, size_t at, float value) {
    long milli = lroundf(value * 1000.0f);
    unsigned long whole = (unsigned long)labs(milli);
    return append(out, size, at, "%s%lu.%03lu", milli < 0 ? "-" : "", whole / 1000UL, whole % 1000UL);
}

// Reads one finite number; false if the text is anything else.
inline bool parse_number(const char* text, float* value) {
    if (text == nullptr || *text == '\0') return false;
    char* end = nullptr;
    float x = strtof(text, &end);
    if (end == text || *end != '\0' || !isfinite(x)) return false;
    *value = x;
    return true;
}

// ============================================================================== controller
// Turns command lines into ramped motor outputs. Times are milliseconds that may wrap round (millis()).
class Controller {
  public:
    // ---- what the hardware layer has to put on the pins
    bool drivers_on() const { return enabled_; }        // enable inputs of the four driver boards
    float duty_left() const { return duty_left_; }      // signed PWM fraction, positive = forward
    float duty_right() const { return duty_right_; }

    // ---- state
    bool armed() const { return armed_; }
    Twist twist() const { return twist_; }
    uint32_t link_losses() const { return link_losses_; }
    bool active(uint32_t now) const {                   // armed and fresh drive commands are arriving
        return armed_ && has_command_ && (uint32_t)(now - last_command_) < COMMAND_TIMEOUT_MS;
    }
    const char* state(uint32_t now) const { return !armed_ ? "DISARMED" : active(now) ? "RUN" : "ARMED"; }

    // Any byte from the PC: the link is alive.
    void heard(uint32_t now) {
        last_rx_ = now;
        have_rx_ = true;
    }

    // One line from the PC (without the line end). `answer` gets the line to send back, or "" for none.
    void command(const char* line, uint32_t now, char* answer, size_t size) {
        if (size > 0) answer[0] = '\0';
        char copy[LINE_MAX + 1];
        strncpy(copy, line, LINE_MAX);
        copy[LINE_MAX] = '\0';
        char* part[4] = {nullptr, nullptr, nullptr, nullptr};
        int parts = 0;
        for (char* p = copy; *p != '\0';) {
            while (*p == ' ' || *p == '\t') *p++ = '\0';
            if (*p == '\0') break;
            if (parts < 4) part[parts] = p;
            ++parts;                                     // counts on beyond 4 so that extra words are noticed
            while (*p != '\0' && *p != ' ' && *p != '\t') ++p;
        }
        if (parts == 0) return;
        char op = part[0][1] == '\0' ? part[0][0] : '\0';
        if (op >= 'a' && op <= 'z') op = (char)(op - 'a' + 'A');
        if (op == 'T' || op == 'I' || op == 'E' || op == 'P') return;   // our own output echoed by a terminal

        float a = 0.0f, b = 0.0f;
        if ((op == 'V' || op == 'M') && parts == 3 && parse_number(part[1], &a) && parse_number(part[2], &b)) {
            Twist wanted = op == 'M' ? unmix(clampf(a, -1.0f, 1.0f), clampf(b, -1.0f, 1.0f)) : Twist{a, b};
            wanted = limit_twist(wanted.v, wanted.w);
            last_drive_ = now;
            have_drive_ = true;
            drive_stale_ = false;
            if (wanted.v != 0.0f || wanted.w != 0.0f) {
                last_motion_ = now;
                have_motion_ = true;
            }
            if (armed_) {                                // disarmed: heard, not obeyed
                target_ = wanted;
                last_command_ = now;
                has_command_ = true;
            }
            return;
        }
        if (op == 'S' && parts == 1) {
            target_ = {0.0f, 0.0f};
            has_command_ = false;
            have_motion_ = false;
            return;
        }
        if (op == 'A' && parts == 2 && part[1][1] == '\0' && (part[1][0] == '0' || part[1][0] == '1')) {
            if (part[1][0] == '0') {
                disarm();
            } else if (!armed_) {
                if (have_motion_ && (uint32_t)(now - last_motion_) < COMMAND_TIMEOUT_MS) {
                    append(answer, size, 0, "E arm refused: let go of the drive controls first");
                    return;
                }
                target_ = {0.0f, 0.0f};
                has_command_ = false;
                armed_ = true;
            }
            return;
        }
        if (op == 'H' && parts <= 2) {
            if (parts == 2) {
                char* end = nullptr;
                unsigned long number = strtoul(part[1], &end, 10);
                if (end == part[1] || *end != '\0') {
                    append(answer, size, 0, "E %.32s", line);
                    return;
                }
                ack_ = (uint32_t)number;
                append(answer, size, 0, "P %lu", number);
            }
            return;
        }
        if (op == '?' && parts == 1) {
            settings(answer, size);
            return;
        }
        append(answer, size, 0, "E %.32s", line);
    }

    // One control step: link and command time-outs, ramps, mixing. dt in seconds.
    void update(uint32_t now, float dt) {
        if (armed_ && !(have_rx_ && (uint32_t)(now - last_rx_) < LINK_TIMEOUT_MS)) {
            armed_ = false;                              // the PC is gone: it has to arm again
            ++link_losses_;
        }
        if (!active(now)) {
            target_ = {0.0f, 0.0f};
            has_command_ = false;
        }
        if (have_drive_ && (uint32_t)(now - last_drive_) >= COMMAND_AGE_MAX_MS) drive_stale_ = true;
        float v = ramp(twist_.v, target_.v, LINEAR_ACCEL, LINEAR_DECEL, dt);
        float w = ramp(twist_.w, target_.w, ANGULAR_ACCEL, ANGULAR_DECEL, dt);
        twist_ = limit_twist(v, w);                      // v and w ramp separately: keep the pair in budget
        Sides sides = mix(twist_);
        duty_left_ = duty_for(sides.left * LEFT_TRIM);
        duty_right_ = duty_for(sides.right * RIGHT_TRIM);
        // boards on while commanded or still slowing down; at rest without commands they are off (motors free)
        enabled_ = active(now) || twist_.v != 0.0f || twist_.w != 0.0f;
        if (!enabled_) duty_left_ = duty_right_ = 0.0f;
    }

    // Disarm: PWM away and drivers off at once, no ramp. Also the reaction to a fault.
    void disarm() {
        armed_ = false;
        target_ = twist_ = {0.0f, 0.0f};
        duty_left_ = duty_right_ = 0.0f;
        has_command_ = false;
        enabled_ = false;
    }

    // The status line, which is also the Teensy's heartbeat.
    void telemetry(uint32_t now, char* out, size_t size) const {
        size_t at = append(out, size, 0, "T %s ", state(now));
        at = put_fixed3(out, size, at, twist_.v);
        at = append(out, size, at, " ");
        at = put_fixed3(out, size, at, twist_.w);
        at = append(out, size, at, " %ld %ld %lu %lu", lroundf(duty_left_ * 100.0f), lroundf(duty_right_ * 100.0f),
                    (unsigned long)now, (unsigned long)ack_);
        Sides wanted = mix(target_);
        long age = !have_drive_ ? -1L : drive_stale_ ? (long)COMMAND_AGE_MAX_MS : (long)(uint32_t)(now - last_drive_);
        if (age > (long)COMMAND_AGE_MAX_MS) age = (long)COMMAND_AGE_MAX_MS;
        append(out, size, at, " %ld %ld %ld", lroundf(duty_for(wanted.left * LEFT_TRIM) * 100.0f),
               lroundf(duty_for(wanted.right * RIGHT_TRIM) * 100.0f), age);
    }

    static void settings(char* out, size_t size) {
        size_t at = append(out, size, 0, "I fw=" ROVER_FIRMWARE_VERSION " vmax=");
        at = put_fixed3(out, size, at, MAX_LINEAR);
        at = append(out, size, at, " wmax=");
        at = put_fixed3(out, size, at, MAX_ANGULAR);
        at = append(out, size, at, " track=");
        at = put_fixed3(out, size, at, TRACK_EFFECTIVE);
        at = append(out, size, at, " rpm=%ld min_duty=", lroundf(MOTOR_RPM));
        at = put_fixed3(out, size, at, MIN_DUTY);
        at = append(out, size, at, " max_duty=");
        at = put_fixed3(out, size, at, MAX_DUTY);
        append(out, size, at, " timeout=%lu link_timeout=%lu", (unsigned long)COMMAND_TIMEOUT_MS,
               (unsigned long)LINK_TIMEOUT_MS);
    }

  private:
    Twist target_{0.0f, 0.0f};          // commanded twist, already within limits
    Twist twist_{0.0f, 0.0f};           // ramped twist actually being driven
    float duty_left_ = 0.0f;
    float duty_right_ = 0.0f;
    bool armed_ = false;
    bool enabled_ = false;
    bool has_command_ = false;
    bool have_rx_ = false;
    bool have_motion_ = false;
    bool have_drive_ = false;           // a valid V / M line has arrived at some time
    bool drive_stale_ = false;          // ... and it is so long ago that its age is no longer counted
    uint32_t last_command_ = 0;         // time of the last valid V / M line while armed
    uint32_t last_rx_ = 0;              // time of the last byte from the PC
    uint32_t last_motion_ = 0;          // time of the last V / M line that asked for motion, armed or not
    uint32_t last_drive_ = 0;           // time of the last valid V / M line, armed or not, zero or not
    uint32_t ack_ = 0;                  // number of the last heartbeat from the PC
    uint32_t link_losses_ = 0;          // how often the PC went silent while armed
};

// ============================================================================== line assembly
// Collects bytes into lines without ever blocking. Lines longer than LINE_MAX are dropped whole.
class LineReader {
  public:
    // Feed one byte; returns the finished line when this byte ended one, else nullptr.
    const char* feed(char ch) {
        if (ch == '\n' || ch == '\r') {
            bool usable = length_ > 0 && !overflow_;
            buffer_[length_] = '\0';
            length_ = 0;
            overflow_ = false;
            return usable ? buffer_ : nullptr;
        }
        if (length_ < LINE_MAX) {
            buffer_[length_++] = ch;
        } else {
            overflow_ = true;                            // garbage: drop everything up to the next line end
        }
        return nullptr;
    }

  private:
    char buffer_[LINE_MAX + 1] = {0};
    size_t length_ = 0;
    bool overflow_ = false;
};

}   // namespace rover
