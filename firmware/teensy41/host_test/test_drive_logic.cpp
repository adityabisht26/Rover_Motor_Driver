// Tests of the firmware's logic (src/drive_logic.h) on the PC. No Teensy, no pins, no motors.
//     ./run_tests.sh
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "../src/drive_logic.h"

using namespace rover;

static int failures = 0;
static int checks = 0;

#define CHECK(condition)                                                              \
    do {                                                                              \
        ++checks;                                                                     \
        if (!(condition)) {                                                           \
            ++failures;                                                               \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #condition);          \
        }                                                                             \
    } while (0)

static bool near(float a, float b, float tolerance = 1e-4f) { return std::fabs(a - b) <= tolerance; }

// A controller with a clock, driven the way main.cpp drives it.
struct Bench {
    Controller c;
    uint32_t now;

    explicit Bench(uint32_t start = 1000) : now(start) {}

    std::string say(const char* line) {              // the PC sends a line
        char answer[REPLY_MAX];
        c.heard(now);
        c.command(line, now, answer, sizeof(answer));
        return answer;
    }
    void run(uint32_t ms, const char* repeat = nullptr, uint32_t every = 50) {   // time passes
        for (uint32_t t = 0; t < ms; t += LOOP_MS) {
            if (repeat != nullptr && t % every == 0) say(repeat);
            c.update(now, LOOP_MS / 1000.0f);
            now += LOOP_MS;
        }
    }
    std::string telemetry() {
        char line[REPLY_MAX];
        c.telemetry(now, line, sizeof(line));
        return line;
    }
    void arm() { CHECK(say("A 1").empty() && c.armed()); }
};

static void drive_maths() {
    CHECK(near(MAX_LINEAR, 0.8168f, 1e-3f) && near(MAX_ANGULAR, 0.7072f, 1e-3f));
    Twist t = limit_twist(5.0f, 0.0f);
    CHECK(near(t.v, MAX_LINEAR) && t.w == 0.0f);
    t = limit_twist(MAX_LINEAR, MAX_ANGULAR);        // turning has priority: no forward speed is left
    CHECK(near(t.v, 0.0f) && near(t.w, MAX_ANGULAR));
    t = limit_twist(0.5f, 0.3f);
    Sides s = mix(t);
    CHECK(std::fabs(s.left) <= 1.0001f && std::fabs(s.right) <= 1.0001f && s.right > s.left);
    Twist back = unmix(s.left, s.right);
    CHECK(near(back.v, t.v) && near(back.w, t.w));
    s = mix({MAX_LINEAR, 0.0f});
    CHECK(near(s.left, 1.0f) && near(s.right, 1.0f));
    s = mix({0.0f, MAX_ANGULAR});                    // spin to the left: left side backwards
    CHECK(near(s.left, -1.0f) && near(s.right, 1.0f));
}

static void ramps_and_duty() {
    CHECK(near(ramp(0.0f, 1.0f, 1.0f, 2.0f, 0.1f), 0.1f));          // speeding up
    CHECK(near(ramp(1.0f, 0.0f, 1.0f, 2.0f, 0.1f), 0.8f));          // slowing is quicker
    CHECK(ramp(0.05f, -1.0f, 1.0f, 2.0f, 0.1f) == 0.0f);            // a reversal stops at zero first
    CHECK(near(ramp(0.0f, -1.0f, 1.0f, 2.0f, 0.1f), -0.1f));
    CHECK(ramp(0.95f, 1.0f, 1.0f, 2.0f, 0.1f) == 1.0f);             // lands exactly on the target
    CHECK(duty_for(0.0f) == 0.0f && duty_for(0.01f) == 0.0f && duty_for(-0.01f) == 0.0f);
    CHECK(near(duty_for(1.0f), MAX_DUTY) && near(duty_for(-1.0f), -MAX_DUTY) && near(duty_for(3.0f), MAX_DUTY));
    CHECK(duty_for(0.02f) >= MIN_DUTY && duty_for(-0.5f) < -MIN_DUTY);
}

static void starts_disarmed_and_ignores_drive_commands() {
    Bench b;
    CHECK(!b.c.armed() && !b.c.drivers_on());
    b.run(1000, "V 0.5 0.0");
    CHECK(!b.c.drivers_on() && b.c.duty_left() == 0.0f && b.c.twist().v == 0.0f);
    CHECK(b.telemetry().rfind("T DISARMED 0.000 0.000 0 0 ", 0) == 0);
    b.run(1000, "M 1 1");
    CHECK(!b.c.drivers_on() && b.c.duty_right() == 0.0f);
}

static void arming_is_refused_while_a_drive_command_is_held() {
    Bench b;
    b.run(300, "V 0.5 0.0");
    CHECK(b.say("A 1").rfind("E arm refused", 0) == 0 && !b.c.armed());
    b.run(600, "V 0 0");                             // controls released for longer than the time-out
    b.arm();
    Bench quiet;
    quiet.arm();                                     // nothing held: armed at once
    Bench stopped;
    stopped.run(100, "V 0.5 0");
    stopped.say("S");                                // an explicit stop also counts as letting go
    stopped.arm();
}

static void armed_it_drives_ramps_and_times_out() {
    Bench b;
    b.arm();
    CHECK(b.telemetry().rfind("T ARMED ", 0) == 0 && !b.c.drivers_on());
    b.run(100, "V 0.6 0.0");
    CHECK(b.c.drivers_on() && near(b.c.twist().v, 0.1f, 0.011f));           // 1 m/s^2
    CHECK(b.c.duty_left() > 0.0f && near(b.c.duty_left(), b.c.duty_right()));
    CHECK(b.telemetry().rfind("T RUN ", 0) == 0);
    b.run(900, "V 0.6 0.0");
    CHECK(near(b.c.twist().v, 0.6f));
    b.run(COMMAND_TIMEOUT_MS + 20);                  // the PC stops sending drive commands
    CHECK(b.c.twist().v < 0.6f && b.c.drivers_on());                       // slowing down, still driven
    b.run(400, "H 7");                               // heartbeats keep the link, not the motion
    CHECK(b.c.twist().v == 0.0f && !b.c.drivers_on() && b.c.armed());
    CHECK(b.telemetry().rfind("T ARMED 0.000 0.000 0 0 ", 0) == 0);
}

static void a_turn_and_a_reversal() {
    Bench b;
    b.arm();
    b.run(1500, "V 0.0 0.7");                        // spin to the left
    CHECK(b.c.duty_left() < 0.0f && b.c.duty_right() > 0.0f && near(b.c.twist().w, 0.7f));
    Bench r;
    r.arm();
    r.run(1000, "V 0.5 0");
    bool crossed_at_zero = false;
    float before = r.c.twist().v;
    for (int i = 0; i < 200; ++i) {
        r.run(LOOP_MS, "V -0.5 0", LOOP_MS);
        float v = r.c.twist().v;
        if (before > 0.0f && v <= 0.0f) crossed_at_zero = v == 0.0f;
        before = v;
    }
    CHECK(crossed_at_zero && near(r.c.twist().v, -0.5f));
}

static void disarming_cuts_the_motors_at_once() {
    Bench b;
    b.arm();
    b.run(1000, "V 0.8 0");
    CHECK(b.c.drivers_on() && b.c.duty_left() > 0.5f);
    CHECK(b.say("A 0").empty());
    CHECK(!b.c.armed() && !b.c.drivers_on() && b.c.duty_left() == 0.0f && b.c.twist().v == 0.0f);
    b.run(500, "V 0.8 0");                           // still held: nothing happens
    CHECK(!b.c.drivers_on() && b.c.twist().v == 0.0f);
    CHECK(b.say("A 1").rfind("E arm refused", 0) == 0);
}

static void a_silent_pc_disarms() {
    Bench b;
    b.arm();
    b.run(1000, "V 0.5 0");
    b.run(LINK_TIMEOUT_MS + 50);                     // cable pulled
    CHECK(!b.c.armed() && !b.c.drivers_on() && b.c.twist().v == 0.0f && b.c.link_losses() == 1);
    b.run(300, "V 0.5 0");                           // the PC is back and still sending: not obeyed
    CHECK(!b.c.drivers_on());
    Bench idle;
    idle.arm();
    idle.run(5000, "H 1", 200);                      // heartbeats alone keep it armed
    CHECK(idle.c.armed());
}

static void lines_that_are_not_commands() {
    Bench b;
    CHECK(b.say("X 1 2") == "E X 1 2" && b.say("V 1") == "E V 1" && b.say("V a b") == "E V a b");
    CHECK(b.say("V nan 0") == "E V nan 0" && b.say("V inf 0") == "E V inf 0" && b.say("V 1 2 3") == "E V 1 2 3");
    CHECK(b.say("A 2") == "E A 2" && b.say("A") == "E A" && b.say("H x") == "E H x" && b.say("S 1") == "E S 1");
    CHECK(b.say("").empty() && b.say("   ").empty());
    CHECK(b.say("T RUN 0 0 0 0 1 2").empty() && b.say("E something").empty());     // our own output echoed
    CHECK(b.say("P 5").empty());
    CHECK(b.say("VV 1 2") == "E VV 1 2");
    std::string longer = b.say("0123456789012345678901234567890123456789");
    CHECK(longer.size() == 2 + 32);                  // the echo of a bad line is cut short
    CHECK(b.say("v 0 0").empty() && b.say("a 1").empty() && b.c.armed());          // lower case is accepted
}

static void heartbeat_number_and_uptime_come_back() {
    Bench b(123456);
    CHECK(b.say("H 41") == "P 41");                  // answered at once, so that the PC can time the round trip
    CHECK(b.telemetry() == "T DISARMED 0.000 0.000 0 0 123456 41 0 0 -1");
    CHECK(b.say("H").empty());
    CHECK(b.telemetry() == "T DISARMED 0.000 0.000 0 0 123456 41 0 0 -1");
    b.arm();
    b.run(1000, "V -0.3 0.2");
    std::string line = b.telemetry();
    CHECK(line.rfind("T RUN -0.300 0.200 -", 0) == 0);
}

static void target_and_command_age_are_reported() {
    Bench b;
    b.run(300, "V 0.4 0", 100);                      // disarmed: the command is heard, the target stays zero
    CHECK(b.telemetry() == "T DISARMED 0.000 0.000 0 0 1300 0 0 0 100");
    b.say("S");
    b.run(COMMAND_TIMEOUT_MS + 10);
    b.arm();
    b.run(200, "V -0.3 0.2");                        // speeds: left (-0.3 - 0.231) / 0.817 = -0.650, right -0.084
    std::string line = b.telemetry();                // as PWM: -(0.08 + 0.92 * 0.650) = -68 %, right -16 %
    CHECK(line.size() > 11 && line.compare(line.size() - 11, 11, " -68 -16 50") == 0);
    CHECK(b.c.twist().v > -0.3f && b.c.duty_left() > -0.60f);       // still ramping: the output is behind it
    b.run(1500, "V -0.3 0.2");                       // ramps done: output and target are the same number
    line = b.telemetry();
    CHECK(line.find(" -68 -16 ") != std::string::npos && line.compare(line.size() - 11, 11, " -68 -16 50") == 0);
    b.run(300, "M 1 1");
    line = b.telemetry();
    CHECK(line.compare(line.size() - 11, 11, " 100 100 50") == 0);
    b.run(COMMAND_TIMEOUT_MS + 100, "H 1", 100);     // commands stop: the target falls to zero, the age counts on
    line = b.telemetry();
    CHECK(line.compare(line.size() - 8, 8, " 0 0 650") == 0);
    Bench old(4294000000u);                          // a clock about to wrap round, and a very old command
    old.say("V 0 0");
    old.run(COMMAND_AGE_MAX_MS + 2000, "H 1", 500);
    line = old.telemetry();
    CHECK(line.compare(line.size() - 6, 6, " 99999") == 0);
    old.now = 4294000000u + 5u;                      // the clock has gone once round since that command:
    old.c.update(old.now, 0.01f);                    // by the clock alone it would look 5 ms old
    line = old.telemetry();
    CHECK(line.compare(line.size() - 6, 6, " 99999") == 0);
    old.say("V 0 0");
    line = old.telemetry();
    CHECK(line.compare(line.size() - 2, 2, " 0") == 0);
}

static void settings_line() {
    Bench b;
    std::string line = b.say("?");
    CHECK(line.rfind("I fw=2.1 vmax=0.817 wmax=0.707 track=2.310 rpm=60 min_duty=0.080 max_duty=1.000 ", 0) == 0);
    CHECK(line.find("timeout=500 link_timeout=2000") != std::string::npos && line.size() < REPLY_MAX);
}

static void the_clock_may_wrap_round() {
    Bench b(0xFFFFFF00u);                            // 256 ms before millis() starts again at zero
    b.arm();
    b.run(1000, "V 0.5 0");
    CHECK(b.now < 1000u && b.c.armed() && near(b.c.twist().v, 0.5f));
    b.run(COMMAND_TIMEOUT_MS + 400, "H 1", 100);
    CHECK(b.c.twist().v == 0.0f && b.c.armed());
}

static void line_reader() {
    LineReader r;
    const char* text = "V 1 2\r\n\n?\n";
    int lines = 0;
    std::string first, second;
    for (const char* p = text; *p != '\0'; ++p) {
        const char* line = r.feed(*p);
        if (line != nullptr) (lines++ == 0 ? first : second) = line;
    }
    CHECK(lines == 2 && first == "V 1 2" && second == "?");
    std::string noise(200, 'x');                     // too long: dropped whole, the next line is read
    bool got = false;
    for (char ch : noise) got |= r.feed(ch) != nullptr;
    CHECK(!got && r.feed('\n') == nullptr);
    for (const char* p = "S"; *p != '\0'; ++p) r.feed(*p);
    const char* line = r.feed('\n');
    CHECK(line != nullptr && std::strcmp(line, "S") == 0);
}

static void small_buffers_are_not_overrun() {
    Controller c;
    char tiny[8] = {0};
    char fence = 'F';
    (void)fence;
    c.telemetry(5, tiny, sizeof(tiny));
    CHECK(std::strlen(tiny) < sizeof(tiny));
    Controller::settings(tiny, sizeof(tiny));
    CHECK(std::strlen(tiny) < sizeof(tiny));
    c.command("nonsense that is long", 5, tiny, sizeof(tiny));
    CHECK(std::strlen(tiny) < sizeof(tiny));
}

int main() {
    drive_maths();
    ramps_and_duty();
    starts_disarmed_and_ignores_drive_commands();
    arming_is_refused_while_a_drive_command_is_held();
    armed_it_drives_ramps_and_times_out();
    a_turn_and_a_reversal();
    disarming_cuts_the_motors_at_once();
    a_silent_pc_disarms();
    lines_that_are_not_commands();
    heartbeat_number_and_uptime_come_back();
    target_and_command_age_are_reported();
    settings_line();
    the_clock_may_wrap_round();
    line_reader();
    small_buffers_are_not_overrun();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
