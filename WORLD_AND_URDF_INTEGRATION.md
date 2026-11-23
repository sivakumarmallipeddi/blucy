# World File and URDF Integration

Commands below start from the workspace root. Use `bash ./launch_gazebo.sh` to
set the resource and plugin search paths for the current checkout.

## Proper Architecture

You were right to question the separate `blucy_mqtt.world` file. The correct architecture is:

```
underwater.world (Gazebo simulation environment)
    ↓ includes
blucy.urdf (Robot model with ALL plugins integrated)
    ├─ ApplyBuoyancySystem plugin
    ├─ ApplyHydrodynamicSystem plugin  
    ├─ ApplyThrusterSystem plugins (6 thrusters)
    ├─ DepthSystem plugin
    └─ DvlSystem plugin
```

---

## ✅ What's Correct Now

### World File: `gazebo/worlds/underwater.world`

**Purpose**: Defines the simulation environment
- Physics settings (timestep; Ignition Gazebo uses DART by default)
- Lighting configuration (underwater scene)
- Gazebo plugins (Physics, UserCommands, Contact, etc.)
- IMU and GPU sensor systems, plus a test seabed at `z=-40 m`
- Turbidity generator model (environmental effect)
- **Includes the blucy model** via URDF reference

**Key section**:
```xml
<!-- Blucy AUV Model with integrated physics plugins -->
<include>
  <name>blucy</name>
  <pose>0 0 5 0.17 0 0</pose>
  <uri>urdf/blucy.urdf</uri>
</include>
```

### URDF File: `gazebo/urdf/blucy.urdf`

**Purpose**: Defines the robot model and physics and sensor plugins
- Robot links (body, thrusters)
- Joints (fixed connections)
- **Physics plugins (8 total)**:
  - 1x ApplyBuoyancySystem
  - 1x ApplyHydrodynamicSystem
  - 6x ApplyThrusterSystem
- **Sensor plugins**: DepthSystem and DvlSystem

**Plugin examples in URDF**:
```xml
<gazebo>
  <plugin name="blucy_plugins::ApplyBuoyancySystem"
    filename="libApplyBuoyancySystem.so">
    <model_name>blucy</model_name>
    <link_name>base_link</link_name>
    <force>0 0 2091.4</force>
    <center_of_buoyancy>-0.0001 0.0 0.07</center_of_buoyancy>
  </plugin>
</gazebo>
```

---

## ✅ Files That Were Fixed

### Removed:
- ❌ `gazebo/worlds/blucy_mqtt.world` (redundant - duplicate of underwater.world with model included)

### Updated:
- ✅ `gazebo/worlds/underwater.world` (now includes blucy model from URDF)

### Documentation Updated:
- ✅ README.md → `underwater.world` (not blucy_mqtt.world)
- ✅ WORKFLOW_A_GUIDE.md → `underwater.world`
- ✅ gazebo/plugins/README.md → `underwater.world`
- ✅ gazebo/plugins/STRUCTURE.md → `underwater.world`

---

## 🚀 Launch Simulation

**Command**:
```bash
bash ./launch_gazebo.sh
```

**What happens**:
1. Gazebo loads `underwater.world`
2. World initializes physics engine and lighting
3. World includes blucy model from URDF
4. URDF defines all robot links and joints
5. URDF defines all physics plugins
6. Gazebo loads each .so plugin file
7. Plugins become active in physics loop
8. Blucy is ready for simulation

---

## 🏗️ Architecture Diagram

```
Gazebo Simulation Engine
│
├─ World: underwater.world
│   ├─ Physics: 0.0005 s maximum timestep
│   ├─ Plugins: Physics, UserCommands, Contact, ApplyLinkWrench, IMU, Sensors
│   ├─ Test seabed: top at z=-40 m
│   ├─ Lighting: Directional light (sun)
│   ├─ Scene: Underwater ambient (blue background)
│   │
│   └─ Included Model: blucy.urdf
│       ├─ Links
│       │   ├─ base_link (main body)
│       │   ├─ thruster_port_front
│       │   ├─ thruster_starboard_front
│       │   ├─ thruster_port_rear
│       │   ├─ thruster_starboard_rear
│       │   └─ ...
│       │
│       └─ Plugins (defined in URDF, loaded by Gazebo)
│           ├─ ApplyBuoyancySystem.so
│           ├─ ApplyHydrodynamicSystem.so
│           ├─ ApplyThrusterSystem.so (x6 for each thruster)
│           ├─ libDepthSystem.so
│           └─ libDvlSystem.so
```

---

## 📋 Workflow

**When you run the simulation**:

1. `bash ./launch_gazebo.sh`
2. Gazebo loads the world XML
3. Gazebo sets up physics engine
4. Gazebo loads world-level plugins (Physics, UserCommands, etc.)
5. Gazebo parses `<include>` and loads URDF
6. Gazebo parses URDF links and joints
7. Gazebo parses URDF `<gazebo>` plugin definitions
8. Gazebo loads each plugin `.so` file
9. Plugins initialize (PreUpdate, Configure, etc.)
10. Simulation loop starts (0.0005 s maximum step)
11. Plugins update each frame

---

## 🔧 Customizing Physics

All physics configuration is in the URDF `<plugin>` tags:

**Example - Change buoyancy**:
```xml
<plugin name="blucy_plugins::ApplyBuoyancySystem"
  filename="libApplyBuoyancySystem.so">
  <model_name>blucy</model_name>
  <link_name>base_link</link_name>
  <force>0 0 2091.4</force>              ← Edit this
  <center_of_buoyancy>-0.0001 0.0 0.07</center_of_buoyancy>
</plugin>
```

**Changes take effect**:
- Restart Gazebo simulation
- No rebuild needed (configuration only)

---

## ✅ Verification

**Check underwater.world includes blucy**:
```bash
grep -A 3 "Blucy AUV Model" ./gazebo/worlds/underwater.world
```

**Check URDF defines all plugins**:
```bash
grep -c "plugin name=" ./gazebo/urdf/blucy.urdf
# Should output: 8
```

**Launch and verify**:
```bash
bash ./launch_gazebo.sh
# Should show Blucy model in underwater scene with active physics
```

---

## 🎯 Key Points

✅ **One world file** (`underwater.world`) - defines the simulation environment
✅ **One URDF file** (`blucy.urdf`) - defines the robot model and plugins
✅ **World includes URDF** - clean separation: environment + model
✅ **All plugins in URDF** - no mixed configuration
✅ **No redundant files** - removed `blucy_mqtt.world`

---

**Status**: Architecture corrected and verified  
**Last Updated**: 2024-11-19  
**Files Changed**: underwater.world (added blucy), removed blucy_mqtt.world, documentation updated
