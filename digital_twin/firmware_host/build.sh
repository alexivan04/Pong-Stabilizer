#!/bin/sh
# Builds the Teensy firmware (teensy_code/src, unchanged) as a shared library
# for the digital twin: libfirmware.so in this folder.
set -e
cd "$(dirname "$0")"
FW=../../teensy_code
# EXTRA_FLAGS / OUT: other builds, e.g. EXTRA_FLAGS=-DBOUNCE_DRY_RUN OUT=libfirmware_dry.so
g++ -O2 -std=c++17 -fPIC -shared -pthread -w $EXTRA_FLAGS \
    -Ishim -I"$FW/include" -Dmain=firmware_main \
    host.cpp "$FW/src/main.cpp" "$FW/src/inverseKinematics.cpp" \
    "$FW/src/stepperWrapper.cpp" "$FW/src/uartComm.cpp" "$FW/src/dryRun.cpp" "$FW/src/bounce.cpp" "$FW/src/modelControl.cpp" \
    -o "${OUT:-libfirmware.so}"
echo "built $(pwd)/${OUT:-libfirmware.so}"
