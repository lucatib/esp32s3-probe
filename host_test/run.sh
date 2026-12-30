#!/bin/sh
# Compila ed esegue le prove su Linux (o macOS) con g++.
set -e
cd "$(dirname "$0")/.."
mkdir -p host_test/build
g++ -std=gnu++17 -O1 -g -Wall -Wextra -DPROBE_HOST -I src -I host_test \
  src/dap.cpp src/jlink.cpp src/pic18.cpp src/gdb.cpp host_test/sim.cpp host_test/test_main.cpp \
  -o host_test/build/probe_sim
exec host_test/build/probe_sim "$@"
