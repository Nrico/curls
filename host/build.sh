#!/bin/sh
# Desktop simulator: builds the same engine that runs on the ESP32 and writes frames as PPM files.
cd "$(dirname "$0")/.."
g++ -O2 -std=c++17 -o host/host host/host_main.cpp lib/puppet/puppet.cpp lib/puppet/assets_a.cpp lib/puppet/assets_b.cpp
echo "built host/host  -  try:  ./host/host host/example_script.txt"
