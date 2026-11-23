#!/usr/bin/env bash
set -eu

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
plugins="$root/gazebo/plugins/lib"
for library in libApplyBuoyancySystem.so libApplyHydrodynamicSystem.so libApplyThrusterSystem.so libDepthSystem.so libDvlSystem.so; do
  if [ ! -f "$plugins/$library" ]; then
    printf 'Missing %s. Build and install the plugins; see README.md.\n' "$plugins/$library" >&2
    exit 1
  fi
done

export IGN_GAZEBO_RESOURCE_PATH="$root/gazebo${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$plugins${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:+:$IGN_GAZEBO_SYSTEM_PLUGIN_PATH}"
exec ign gazebo "$@" "$root/gazebo/worlds/underwater.world"
