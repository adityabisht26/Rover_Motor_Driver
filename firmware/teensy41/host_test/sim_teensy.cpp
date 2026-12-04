// A stand-in for the Teensy on the PC: the firmware's real logic (src/drive_logic.h) behind a pseudo serial
// port. No pins and no motors; it is for trying the bridge and the driving window without the rover.
//
//     ./run_tests.sh                    builds it
//     ./sim_teensy                      prints the port to use, e.g. /dev/pts/7
//     ros2 run rover_control teensy_bridge --ros-args -p port:=/dev/pts/7
//
// With -v it prints every change of the driver enable and of the PWM it would put on the motors.
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstring>

#include "../src/drive_logic.h"

// Milliseconds since this program started, as on the Teensy, where millis() counts from power-up.
static uint32_t millis() {
    static long long started = -1;
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    long long now = t.tv_sec * 1000LL + t.tv_nsec / 1000000LL;
    if (started < 0) started = now;
    return (uint32_t)(now - started);
}

int main(int argc, char** argv) {
    bool verbose = argc > 1 && std::strcmp(argv[1], "-v") == 0;
    int port = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (port < 0 || grantpt(port) != 0 || unlockpt(port) != 0) {
        std::perror("pseudo terminal");
        return 1;
    }
    termios raw{};
    tcgetattr(port, &raw);
    cfmakeraw(&raw);
    tcsetattr(port, TCSANOW, &raw);
    std::printf("simulated Teensy (firmware logic %s) on %s\n", ROVER_FIRMWARE_VERSION, ptsname(port));
    std::fflush(stdout);

    rover::Controller controller;
    rover::LineReader reader;
    char answer[rover::REPLY_MAX];
    uint32_t last_step = millis(), last_telemetry = last_step;
    bool shown_on = false;
    long shown_left = 0, shown_right = 0;

    auto send = [&](const char* text) {
        size_t length = std::strlen(text);
        if (length == 0) return;
        char line[rover::REPLY_MAX + 1];
        std::memcpy(line, text, length);
        line[length] = '\n';
        ssize_t written = write(port, line, length + 1);     // nobody reading: the line is dropped
        (void)written;
    };

    for (;;) {
        pollfd waiting{port, POLLIN, 0};
        poll(&waiting, 1, 2);
        uint32_t now = millis();
        char bytes[128];
        ssize_t count = read(port, bytes, sizeof(bytes));
        for (ssize_t i = 0; i < count; ++i) {
            controller.heard(now);
            const char* line = reader.feed(bytes[i]);
            if (line != nullptr) {
                controller.command(line, now, answer, sizeof(answer));
                send(answer);
            }
        }
        if ((uint32_t)(now - last_step) >= rover::LOOP_MS) {
            uint32_t elapsed = now - last_step;
            last_step = now;
            controller.update(now, (elapsed > 50 ? 50 : elapsed) / 1000.0f);
            long left = lroundf(controller.duty_left() * 100.0f), right = lroundf(controller.duty_right() * 100.0f);
            if (verbose && (controller.drivers_on() != shown_on || left != shown_left || right != shown_right)) {
                std::printf("drivers %s  PWM left %+4ld %%  right %+4ld %%\n", controller.drivers_on() ? "ON " : "off",
                            left, right);
                std::fflush(stdout);
                shown_on = controller.drivers_on();
                shown_left = left;
                shown_right = right;
            }
        }
        if ((uint32_t)(now - last_telemetry) >= rover::TELEMETRY_MS) {
            last_telemetry = now;
            controller.telemetry(now, answer, sizeof(answer));
            send(answer);
        }
    }
}
