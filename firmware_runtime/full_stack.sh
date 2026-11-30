#!/usr/bin/env bash
set -e

echo "Starting Blucy firmware test"
echo "Checking Docker environment"

# Stop here with a clear message if Docker isn't working
if ! docker info > /dev/null 2>&1; then
    echo "Docker is not running. Start Docker Desktop first." >&2
    exit 1
fi

# Folder of this script, so the paths work from anywhere
root="$(cd "$(dirname "$0")/.." && pwd)"

docker run --rm -it \
    --name blucy_firmware_test \
    -v "$root/firmware:/firmware:ro" \
    -w /firmware/rob \
    blucy-firmware-learning \
    bash