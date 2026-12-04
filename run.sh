#!/bin/bash
# Build the image (fast after the first time) and start a fresh simulator.
# Every flight needs a fresh simulator: run this again before each ./fly.sh.
set -e
cd "$(dirname "$0")"

docker build -t fw-sitl .

docker rm -f ardu-sim >/dev/null 2>&1 || true
docker run -d --name ardu-sim --init \
  -p 5762:5762 \
  -v "$PWD/fw_path_planner:/root/proj_ws/src/fw_path_planner:ro" \
  fw-sitl

echo
echo "Simulator starting. Follow its log with:  docker logs -f ardu-sim"
echo "Mission Planner: TCP, host 127.0.0.1, port 5762"
