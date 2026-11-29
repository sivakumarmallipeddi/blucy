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

# WSL: render on the GPU (Mesa D3D12) for a headless server (-s) or a
# separate GUI window (-g). Software rendering (llvmpipe) slows Gazebo below
# real time once the lidar sensors have subscribers. Ogre-Next needs OpenGL
# 4.3; D3D12 reports 4.2, and the override was tested to work for both. The
# combined server+GUI mode (no -s or -g) is not covered.
# Opt out with BLUCY_WSL_GPU=0.
server_only=0
gui_only=0
for argument in "$@"; do
  if [ "$argument" = "-s" ]; then server_only=1; fi
  if [ "$argument" = "-g" ]; then gui_only=1; fi
done
if { [ "$server_only" = 1 ] || [ "$gui_only" = 1 ]; } && [ -e /dev/dxg ] && [ "${BLUCY_WSL_GPU:-1}" != 0 ]; then
  export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
  export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
  export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-4.3}"
  echo "launch_gazebo.sh: WSL GPU rendering enabled (set BLUCY_WSL_GPU=0 to disable)" >&2
fi

export IGN_GAZEBO_RESOURCE_PATH="$root/gazebo${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$plugins${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:+:$IGN_GAZEBO_SYSTEM_PLUGIN_PATH}"
if [ "$gui_only" = 1 ]; then
  # A GUI window that attaches to an already running server.
  exec ign gazebo "$@"
fi
# BLUCY_WORLD selects another world file (used by firmware_runtime/physics_step_compare.sh).
exec ign gazebo "$@" "${BLUCY_WORLD:-$root/gazebo/worlds/underwater.world}"
