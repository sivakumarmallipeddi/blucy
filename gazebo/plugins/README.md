# Blucy Gazebo Plugins

Standalone physics and sensor plugins for Blucy AUV simulation in Gazebo (without ROS2).
Commands below start from the workspace root.

## 📁 Directory Structure

```
gazebo/plugins/
├── CMakeLists.txt       # Build configuration (standalone CMake)
├── README.md            # This file
├── STRUCTURE.md         # Detailed architecture guide
├── src/                 # Source code (editable)
│   ├── physics/
│   │   ├── ApplyBuoyancySystem.cc/hh
│   │   ├── ApplyHydrodynamicSystem.cc/hh
│   │   ├── ApplyThrusterSystem.cc/hh
│   │   └── ModelCenterOfMass.hh
│   └── sensors/
│       ├── DepthSystem.cc
│       └── DvlSystem.cc
├── lib/                 # Compiled binaries (auto-generated)
│   ├── libApplyBuoyancySystem.so
│   ├── libApplyHydrodynamicSystem.so
│   ├── libApplyThrusterSystem.so
│   ├── libDepthSystem.so
│   └── libDvlSystem.so
└── build/               # Build artifacts (CMake generated, can delete)
```

## 🏗️ Build Instructions

### From Clean

```bash
cmake -S gazebo/plugins -B gazebo/plugins/build
cmake --build gazebo/plugins/build -j4
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
```

### After Editing Source

```bash
cmake --build gazebo/plugins/build -j4
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
```

## 📦 Plugins

| Plugin | Purpose | Input | Output |
|--------|---------|-------|--------|
| **libApplyBuoyancySystem.so** | Buoyancy force | Model properties | Upward force |
| **libApplyHydrodynamicSystem.so** | Water drag & added mass | Model velocity | Drag forces |
| **libApplyThrusterSystem.so** | Thruster actuation | Gazebo Transport RPM commands | Thrust forces |
| **libDepthSystem.so** | Ideal miniSVS-mounted depth | Sensor world pose and configured surface height | Gazebo Transport depth in metres |
| **libDvlSystem.so** | Ideal four-ray DVL approximation | Beam ranges and link motion at the DVL mount | Gazebo Transport validity, velocity and ranges |

## 🔗 Integration with Gazebo

Plugins are loaded using library names in the URDF:

```
./gazebo/urdf/blucy.urdf
```

Each `<plugin>` tag specifies:
```xml
<plugin name="blucy_plugins::ApplyBuoyancySystem" filename="libApplyBuoyancySystem.so">
```

The workspace launcher sets `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` to find the
libraries, and `IGN_GAZEBO_RESOURCE_PATH` to find the model. The shared URDF
attaches the depth and DVL plugins to custom sensors at their respective mounts.
Gazebo derives their poses from the fixed joints.

## 🛠️ System Requirements

- **CMake** 3.16 or later
- **Ignition Gazebo** 6 (libignition-gazebo6-dev)
- **Ignition Math** 6 (libignition-math6-dev)
- **C++17** compiler (g++ or clang)

Install on Ubuntu 22.04:
```bash
sudo apt-get install -y cmake libignition-gazebo6-dev libignition-math6-dev
```

## 📖 Documentation

For detailed information, see:
- **`STRUCTURE.md`** - Professional architecture, development workflow, troubleshooting
- **`CMakeLists.txt`** - Build system design and configuration

## 🧪 Testing

Launch simulation:
```bash
bash ./launch_gazebo.sh
```

Should display Blucy AUV with active buoyancy, hydrodynamics, and thruster plugins.

## ⚡ Common Tasks

**Edit a plugin**: Modify file in `src/` → rebuild with `make -j4`

**Clean build**: `rm -rf build/` → rebuild from scratch

**Check plugin dependencies**: 
```bash
ldd ./gazebo/plugins/lib/libApplyBuoyancySystem.so
```

**After moving workspace**: rebuild the plugins and use the launcher; no URDF path edits are needed.

---

**Last Updated**: 2026-11-24 (see `WORKFLOW_A_GUIDE.md` for the whole simulation)  
**Architecture**: Standalone CMake (no ROS2 required)
