#!/bin/bash
# build.sh <readsize> <manifest64> <outname>
set -e
cd /home/claude/simA
U=/home/claude/uecc/micro-ecc-lfota/src
rm -rf build && mkdir build && cp /home/claude/DeviceA_OTA_v2/*.h /home/claude/DeviceA_OTA_v2/*.c /home/claude/DeviceA_OTA_v2/fota_platform_stm32wl.cpp build/ && cp /home/claude/pc_fota_sim/testdata/ota_public_key.h build/
sed -e "s/^const ReadSize FIRMWARE_READ_SIZE  = .*/const ReadSize FIRMWARE_READ_SIZE  = $1;/" \
    -e "s/^const bool     MANIFEST_AS_TWO_64  = .*/const bool     MANIFEST_AS_TWO_64  = $2;/" \
    /home/claude/DeviceA_OTA_v2/DeviceA_OTA.ino > build/sketch.cpp
for f in fota_engine fota_sha256; do gcc -O1 -std=gnu11 -Wall -Wextra -Ibuild -I$U -c build/$f.c -o build/$f.o; done
gcc -O1 -c $U/uECC.c -I$U -o build/uECC.o
g++ -O1 -std=gnu++17 -Wall -Wextra -include Arduino.h -I. -Ibuild -I/home/claude/DeviceB_OTA -I$U \
    build/sketch.cpp build/fota_platform_stm32wl.cpp /home/claude/DeviceB_OTA/block_server.cpp sim_main.cpp \
    build/fota_engine.o build/fota_sha256.o build/uECC.o -o $3
