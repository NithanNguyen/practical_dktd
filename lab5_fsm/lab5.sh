#!/usr/bin/env bash
# Lab 5 CE212 - FSM cho de tai tay may.
#   bash lab5.sh            kiem thu loi FSM tren PC (khong can ESP32): 9 kich ban, bao phu T1..T18
#   bash lab5.sh flash      bien dich + nap firmware gia lap len ESP32 (PlatformIO)
#   bash lab5.sh monitor    mo Serial 115200 (go HELP)
set -e
cd "$(dirname "$0")"
case "${1:-test}" in
  test)
    mkdir -p build
    g++ -std=c++17 -Wall -Wextra -Ifirmware/src test/test_fsm.cpp -o build/test_fsm
    ./build/test_fsm ;;
  flash)   cd firmware && pio run -t upload ;;
  monitor) cd firmware && pio device monitor ;;
  *) sed -n 2,5p "$0"; exit 1 ;;
esac
