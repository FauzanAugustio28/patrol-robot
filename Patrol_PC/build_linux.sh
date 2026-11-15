#!/bin/sh
# Build di Ubuntu: butuh g++  ->  sudo apt install -y build-essential
cd "$(dirname "$0")" && g++ -std=c++17 -O2 -Wall -Wextra src/main.cpp src/input.cpp -o pc_controller && echo "OK: ./pc_controller"
