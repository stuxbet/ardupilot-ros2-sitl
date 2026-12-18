#!/bin/bash
# Build the image (fast after the first time) and start a fresh simulator.
# Every flight needs a fresh simulator: run this again before each ./fly.sh.
set -e
cd "$(dirname "$0")"

DOCKER_IMAGE_NAME=fixed-wing-simulator
CONTAINER_NAME=ardupilot-simulator

docker build -t "$DOCKER_IMAGE_NAME" .

# Each flight gets its own folder for ArduPilot's flight logs (.BIN files),
# named after the date and time the simulator was started.
# Without this the logs would be deleted together with the container.
flight_log_folder="$PWD/flight_logs/$(date +%Y-%m-%d_%H-%M-%S)"
mkdir -p "$flight_log_folder"

docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
docker run -d --name "$CONTAINER_NAME" --init \
  -p 5762:5762 \
  -v "$PWD/fixed_wing_path_planner:/root/project_workspace/src/fixed_wing_path_planner:ro" \
  -v "$flight_log_folder:/simulator_working_directory/logs" \
  "$DOCKER_IMAGE_NAME"

echo
echo "Simulator starting. Follow its log with:  docker logs -f $CONTAINER_NAME"
echo "Mission Planner: TCP, host 127.0.0.1, port 5762"
echo "ArduPilot flight logs for this flight: $flight_log_folder"
