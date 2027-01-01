#!/bin/bash
cd "$(dirname "$0")"
ls /dev/video* 2>&1
./build/vision --mjpeg /dev/video0 > /tmp/ocv.log 2>&1 &
SRV=$!
sleep 2
printf '3\n0\n' | timeout 4 nc 127.0.0.1 8080 | head -10
echo "--- server log ---"
head -6 /tmp/ocv.log
kill $SRV 2>/dev/null
true
