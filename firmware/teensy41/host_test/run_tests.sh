#!/bin/bash
# Builds and runs the firmware's logic tests on the PC, and builds the simulated Teensy. Needs only g++.
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined -o test_drive_logic test_drive_logic.cpp
./test_drive_logic
g++ -std=c++17 -Wall -Wextra -Werror -O1 -o sim_teensy sim_teensy.cpp
echo "built host_test/sim_teensy"
