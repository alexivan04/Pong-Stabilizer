#!/bin/sh
# Builds the Teensy firmware (teensy_code/src, unchanged) as a shared library
# for the digital twin: libfirmware.so in this folder.
set -e
cd "$(dirname "$0")"
FW=../../teensy_code
g++ -O2 -std=c++17 -fPIC -shared -pthread -w \
    -Ishim -I"$FW/include" -Dmain=firmware_main \
    host.cpp "$FW/src/main.cpp" "$FW/src/inverseKinematics.cpp" \
    "$FW/src/stepperWrapper.cpp" "$FW/src/uartComm.cpp" \
    -o libfirmware.so
echo "built $(pwd)/libfirmware.so"
