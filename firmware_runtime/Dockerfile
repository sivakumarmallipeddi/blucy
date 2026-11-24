# Image for the isolated firmware tests (blucy-firmware-baseline).
# It only adds the MQTT broker and client libraries to Ubuntu 22.04 (the same
# release as the host). The firmware itself is NOT in the image: each test
# mounts the firmware folder read-only and mounts the script to run.
# Build: docker build -t blucy-firmware-baseline firmware_runtime
FROM ubuntu:22.04

RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
       libmosquitto1 libstdc++6 mosquitto mosquitto-clients
