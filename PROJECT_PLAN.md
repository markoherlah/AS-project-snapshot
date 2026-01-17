# SubTerrain Challenge - Project Documentation

**Date:** January 17, 2026  
**Team Size:** 5 Developers  
**Deadline:** March 3, 2026 (Code & Documentation) | March 4, 2026 (Presentation)

---

## 1. Project Overview

### 1.1 Objectives

The SubTerrain Challenge is an autonomous UAV (Unmanned Aerial Vehicle) exploration mission with two primary goals:

1. **Lantern Detection & Localization**
   - Detect 4 objects of interest (lanterns) in a cave environment
   - Determine precise 3D positions of each lantern
   - Reference lantern placed at starting point for stereo depth validation
   - Output: Lantern poses (published via ROS topic or written to file)

2. **Environment Mapping**
   - Generate 3D representation of cave environment
   - Options: Voxel-grid (recommended) or mesh representation
   - Use global map for persistent mapping during exploration
   - Output: 3D map (published via ROS topic or written to file)

### 1.2 Core Requirements

**Technical Stack:**
- **OS:** Ubuntu 20.04+ (ROS2 Humble/Iron)
- **Language:** C++ (controller, perception, planning)
- **Simulation:** Unity-based cave environment
- **Communication:** ROS2 topics/services, TCP for sim bridge

**Mandatory Components:**
1. Unity simulation environment with ROS2 bridge
2. Quadrotor attitude/position controller (SE(3) based)
3. Perception pipeline (detection, stereo depth, mapping)
4. Path planning (collision-free trajectory through cave)
5. Trajectory planning (smooth motion execution)
6. State machine (takeoff → exploration → landing)

**Constraints:**
- Autonomous exploration required (no predefined waypoints in cave)
- Predefined waypoint navigation allowed for cave entrance approach
- Single launch file for entire system
- Build from clean Ubuntu installation

---

## 2. Race Drone Specifications

### 2.1 Physical Parameters

| Parameter | Value | Unit |
|-----------|-------|------|
| Mass | 180 | grams |
| Total Weight | < 250 | grams |
| Arm Length / Max Rotor Distance from Center | 0.0707 | m |
| Control Frequency | 250 | Hz |

### 2.2 Drone Geometry

**Coordinate System:**
- **Origin:** Drone center of mass
- **X-axis:** Forward direction
- **Y-axis:** Right direction (starboard)
- **Z-axis:** Upward (perpendicular to rotor plane)

**Rotor Configuration (X-configuration, 45° rotation):**

| Rotor | Position (m) | Description |
|-------|--------------|-------------|
| Rotor 1 | (0.05, 0.05, 0.0) | Front-Left (CW) |
| Rotor 2 | (-0.05, 0.05, 0.0) | Back-Left (CCW) |
| Rotor 3 | (-0.05, -0.05, 0.0) | Back-Right (CW) |
| Rotor 4 | (0.05, -0.05, 0.0) | Front-Right (CCW) |

**Camera Configuration:**

| Camera | Position (m) | Type | Baseline |
|--------|--------------|------|----------|
| Semantic Depth | (0.1, 0.0, 0.0) | Depth sensor | — |
| RGB Left | (0.1, 0.05, 0.0) | RGB stereo | 0.1m |
| RGB Right | (0.1, -0.05, 0.0) | RGB stereo | 0.1m |

All cameras forward-facing for cave navigation.

### 2.3 Controller Parameters

**Control Gains (Aggressive Racing Tuning):**
```yaml
kx: 12.0         # Position gain [N/m]
kv: 5.5          # Velocity gain [N·s/m]
kr: 2.0          # Attitude gain [N·m]
komega: 0.3      # Angular velocity gain [N·m·s/rad]
```

**Physical Constants:**
```yaml
mass: 0.18       # kg
gravity: 9.81    # m/s²
d: 0.0707        # Rotor arm length [m]
cf: 2.2e-5       # Thrust coefficient
cd: 3.8e-6       # Drag coefficient
```

**Inertia Matrix (diagonal):**
```yaml
Ixx: 0.00035     # Roll inertia [kg·m²]
Iyy: 0.00035     # Pitch inertia [kg·m²]
Izz: 0.00068     # Yaw inertia [kg·m²]
```

---

## 3. Project Architecture & Code Structure

### 3.1 Provided Packages

#### **controller_pkg** (Base provided)
- **Purpose:** SE(3) attitude/position controller
- **Node:** `ControllerNode`
- **Subscriptions:** 
  - `/trajectory_msgs/MultiDOFJointTrajectory` (desired state)
  - `/nav_msgs/Odometry` (current state)
- **Publications:** `/mav_msgs/Actuators` (motor commands)
- **Library:** `libcontroller_lib.so` (precompiled)
- **Config:** `controller_params.yaml`

#### **mav_msgs** (Message definitions)
- Custom MAV-specific message types
- Includes: Actuators, AttitudeThrust, RateThrust, etc.
- Eigen conversion utilities for efficient math

#### **mav_planning_msgs** (Trajectory messages)
- Polynomial trajectory definitions
- Obstacle/environment representations
- Polygon with holes for cave mapping

#### **simulation** (Base provided)
- Unity simulation bridge via TCP
- Multiple parser nodes (depth, RGB, fisheye, IMU)
- State corruption for realistic simulation
- Liksocket for TCP image streaming

### 3.2 New Perception Package

#### **perception_pkg** (Implemented)
Three-node pipeline:

**Node 1: LanternDetectorNode**
- Input: Semantic depth camera `/semantic_depth/image`
- Detection: Threshold + morphological ops for bright objects
- Output: 2D detection `/lantern/detection`

**Node 2: StereoDepthNode**
- Input: Synchronized stereo pair (left/right RGB)
- Processing: StereoBM disparity calculation
- Formula: `depth = (baseline × focal_length) / disparity`
- Output: Depth map `/stereo/depth`

**Node 3: PositionEstimatorNode**
- Input: 2D detection + depth map
- Processing: Image-to-camera coordinate conversion
- Output: 3D position `/lantern/position`

### 3.3 Recommended Additional Packages

**Still to implement:**
1. **path_planning_pkg** - Path planning through cave
2. **trajectory_planning_pkg** - Smooth trajectory execution
3. **state_machine_pkg** - Mission state management
4. **mapping_pkg** - Voxel-grid/mesh generation (Octomap)
5. **navigation_pkg** - High-level mission coordination

---

## 4. Implementation Plan

**Timeline:** 2 Weekends (1.5 + 2 days) + 1 Week Between (1-2 Async Days)

### 4.1 Weekend 1: Team Kickoff & Core Development (1.5 Days)

**Friday Evening: Team Kickoff (0.5 days)**
- Architecture review and interface definitions
- Task assignment and team stream setup
- Build system verification
- Simulation environment setup

**Saturday-Sunday (1 day)**

**Stream 1 - Perception (0.5 days)** [Perception Team]
- Build perception pipeline skeleton
- Begin lantern detection algorithm implementation
- Test semantic camera and stereo image capture

**Stream 2 - Planning (0.5 days)** [Planning/Control Team]
- Review and start path planning implementation
- Begin trajectory generation code
- Design state machine architecture

**Deliverable:** Team aligned, core development initiated, skeleton code structure established

### 4.2 Async Week: Continued Development (1-2 Days)

**Independent parallel work (distributed throughout the week):**

**Perception Track (0.5-1 days):**
- Complete lantern detection algorithm
- Integrate stereo depth computation
- Begin position estimation testing

**Planning Track (0.5-1 days):**
- Continue path planning with collision detection
- Complete trajectory generation
- Implement state machine

**Integration Prep (0.25 days):**
- System architect coordinates interfaces
- Prepare integration checklist and test plan

**Deliverable:** Core functionality mostly complete, ready for integration weekend

### 4.3 Weekend 2: Integration & Testing (2 Days)

**Saturday-Sunday:**
1. Full system integration and testing
2. Debug and fix integration issues
3. Optimize control gains and planner parameters
4. Performance benchmarking and timing
5. Code cleanup and documentation
6. Final presentation preparation

**Deliverable:** Complete, tested, documented system ready for March 3 submission

---

## 5. Grading Breakdown (100 points)

### 5.1 Functionality & Performance (80 points)

| Component | Points | Status |
|-----------|--------|--------|
| Perception pipeline | 20 | — |
| Path & trajectory planning | 20 | — |
| Cave entrance arrival | 5 | — |
| Finding all 4 lanterns | 10 | — |
| Environment mapping (voxel/mesh) | 10 | — |
| Full mission completion | 10 | — |
| Mission time | 5 | — |

### 5.2 Code & Architecture Quality (10 points)

- Package/node/function separation: 4p
- Services/topics organization: 4p
- Code quality & readability: 2p

### 5.3 Documentation (10 points)

- Architecture explanation & design: 5p
- Team contribution clarity: 5p

### 5.4 Penalties

- **Up to -30 points:** Code doesn't build or performs differently than documented
- **Individual grading:** Applied if team members contribute unequally

---

## 6. Recommended Team Structure (5 Developers)

### 6.1 Team Organization

#### **Team Lead / System Architect (1 person)**
**Responsible:** Overall system design, integration, timeline
- **Tasks:**
  - Design system architecture and ROS graph
  - Manage package dependencies and interfaces
  - Coordinate between sub-teams
  - Verify system integration
  - Create master launch file
  - Write architecture documentation
- **Skills:** Systems design, ROS expertise, C++
- **Suggested Person:** Most experienced with ROS2

#### **Perception Team (2 people)**
**Responsible:** Lantern detection, depth computation, object localization

**Member 1 - Detection & Depth:**
- Implement/optimize lantern detection algorithm
- Implement stereo depth computation
- Tune detection parameters
- Write perception node documentation

**Member 2 - Position Estimation & Mapping:**
- Implement 3D position estimation from 2D detection + depth
- Integrate Octomap for voxel-grid generation
- Point cloud generation and filtering
- Map visualization and validation
- Perception pipeline testing

**Skills:** Computer vision, OpenCV, ROS, math
**Deliverable:** Accurate lantern positions + environment map

#### **Planning & Control Team (2 people)**
**Responsible:** Path planning, trajectory generation, state machine

**Member 1 - Planning:**
- Implement path planning algorithm (RRT, RRT*, etc.)
- Collision detection with voxel-grid
- Path optimization and smoothing
- Integration with map updates during exploration
- Planning node documentation

**Member 2 - Control & State Machine:**
- Design state machine (takeoff → explore → land)
- Implement trajectory generation (smooth, min-jerk)
- Integrate with controller
- Waypoint navigation to cave entrance
- System-level testing and validation
- README and launch file creation

**Skills:** Path planning, control theory, ROS, C++
**Deliverable:** Autonomous exploration and landing

### 6.2 Key Responsibilities by Phase

| Phase | Team Lead | Perception | Planning/Control |
|-------|-----------|-----------|------------------|
| 1: Foundation | Integration, build | Setup, testing | Controller tuning |
| 2: Perception | Coordination | Detection, depth | Map integration |
| 3: Planning | Coordination | Mapping | Planner, SM |
| 4: Integration | System test | Performance tune | Controller tune |
| 5: Docs | Overview, ROS graph | Perception docs | Planning docs |

### 6.3 Communication & Milestones

**Weekly Meetings:**
- Monday: Plan week, discuss blockers
- Friday: Review progress, adjust timeline

**Interface Contracts:**
- Perception → Planning: Topic `/lantern/position`, `/voxel_grid`
- Planning → Control: Topic `/trajectory_msgs/MultiDOFJointTrajectory`
- Control → Simulation: Topic `/mav_msgs/Actuators`

**Code Review:**
- All PRs reviewed by 1 team member before merge
- Team lead approval for major changes

---

## 7. Key Technical Decisions

### 7.1 Perception Pipeline

**Choice:** Semantic depth camera for detection, stereo RGB for depth
- ✅ Separates detection and depth computation
- ✅ Leverages provided semantic segmentation
- ✅ Robust stereo depth measurement
- ✅ Allows independent optimization

**Alternative:** Use depth directly for detection
- ❌ Less accurate for small objects in noisy depth
- ❌ Harder to tune detection separately

### 7.2 Mapping Strategy

**Choice:** Voxel-grid (Octomap) for environment representation
- ✅ Efficient collision checking for planning
- ✅ Probabilistic: handles sensor uncertainty
- ✅ Updates incrementally during exploration
- ✅ Well-documented with ROS integration

**Alternative:** Mesh reconstruction
- ❌ Harder to maintain during flight
- ❌ More complex collision detection
- ✅ Better for visualization (secondary goal)

### 7.3 Planning Algorithm

**Recommended:** RRT* (Rapidly-exploring Random Tree*)
- ✅ Probabilistically complete for 6-DOF
- ✅ Asymptotically optimal
- ✅ Handles dynamic replanning
- ✅ Works with voxel-grid collision checking

**Alternative:** Potential field / TEB
- ❌ May get stuck in local minima in caves
- ❌ Less suitable for 3D cave structures

### 7.4 Controller

**Existing:** SE(3) controller (precompiled)
- ✅ Theoretically sound (Lie group formulation)
- ✅ Aggressive gains tuned for race drone
- ✅ Already integrated
- ⚠️ May need gain tuning for cave environment

---

## 8. Potential Challenges & Mitigation

### 8.1 Technical Challenges

| Challenge | Risk | Mitigation |
|-----------|------|-----------|
| Perception in dark cave | High | Augment semantic camera, test with simulation lights |
| Planning with dynamic obstacles | Medium | Implement replanning trigger, use probabilistic maps |
| Sim-to-real gap | Medium | Conservative gains, sensor fusion |
| Real-time mapping | Medium | Octree voxel size tuning, downsampling |
| Stereo reliability | Medium | Multi-hypothesis validation, fallback to semantic |

### 8.2 Team Challenges

| Challenge | Risk | Mitigation |
|-----------|------|-----------|
| ROS2 learning curve | Medium | Assign experienced person as lead, pair programming |
| Code integration issues | Medium | Early interface definition, frequent integration tests |
| Time management | High | Weekly milestones, clear task breakdown |
| Communication gaps | Medium | Weekly meetings, shared documentation |

---

## 9. ROS Dependency Graph

```
simulation (Unity bridge)
    ↓
├─ /semantic_depth/image → lantern_detector → /lantern/detection
├─ /rgb/left_image_raw ──┐
└─ /rgb/right_image_raw ─→ stereo_depth → /stereo/depth
                           ↓
                    position_estimator → /lantern/position
                    
/odometry (from simulation)
    ↓
path_planner → /planned_path
    ↓
trajectory_planner → /trajectory_msgs/MultiDOFJointTrajectory
    ↓
controller_node → /mav_msgs/Actuators
    ↓
simulation (motor commands)

/voxel_grid (from mapping_pkg) ← stereo_depth + position_estimator
    ↓
path_planner (collision checking)
```

---

## 10. Key Resources & References

### 10.1 ROS2 Packages Used
- `rclcpp` - ROS2 C++ client
- `tf2` / `tf2_ros` - Coordinate transforms
- `cv_bridge` - OpenCV integration
- `image_transport` - Image streaming
- `message_filters` - Time synchronization
- `octomap_ros` - Voxel-grid mapping
- `moveit` / `ompl` - Motion planning library

### 10.2 Algorithms
- **Detection:** Threshold + morphological operations
- **Stereo matching:** Block matching or Semi-global matching
- **Planning:** RRT* or sampling-based
- **Mapping:** Octree-based probabilistic mapping
- **Control:** SE(3) geometric control

### 10.3 External Libraries
- OpenCV - Computer vision
- Eigen - Linear algebra
- Octomap - 3D mapping
- OMPL - Motion planning

---

## 11. Documentation Checklist

Before March 3 submission:

- [ ] All code committed to GitHub
- [ ] README.md with installation steps
- [ ] README.md with launch instructions
- [ ] ROS dependency graph diagram
- [ ] Architecture overview document
- [ ] Node descriptions (inputs/outputs)
- [ ] Parameter documentation
- [ ] Performance benchmarks and visualizations
- [ ] Team member contributions documented
- [ ] External code sources cited
- [ ] Known limitations and issues listed
- [ ] 5-minute presentation slides prepared

---

## 12. Timeline Summary

**Implementation Period:** Weekend 1 (1.5 days) + Async Week (1-2 days) + Weekend 2 (2 days)

| Work Phase | Duration | Work Type | Deliverable |
|----------|----------|-----------|-------------|
| Weekend 1: Kickoff + Dev | 1.5 days | In-person (Fri eve + Sat-Sun) | Core dev initiated, team aligned |
| Async Week: Development | 1-2 days | Distributed (throughout week) | Core functionality mostly complete |
| Weekend 2: Integration | 2 days | In-person (Sat-Sun) | Complete, tested system |
| **Total** | **4.5-5.5 Days** | Mixed | **Ready for March 3** |

---

## 13. Success Criteria

**Minimum Viable Product (MVP):**
- ✓ Detect reference lantern and output position
- ✓ Navigate to cave entrance via waypoints
- ✓ Begin cave exploration (autonomous)
- ✓ Generate basic voxel-grid map

**Target:**
- ✓ Find all 4 lanterns with >90% confidence
- ✓ Complete full mission autonomously
- ✓ Generate detailed environment map
- ✓ Mission time < 5 minutes

**Stretch Goals:**
- ✓ Real-time 3D visualization
- ✓ Dynamic replanning on obstacles
- ✓ Mesh reconstruction of cave
- ✓ Loop closure detection for mapping

---

**Last Updated:** January 17, 2026  
**Next Review:** Weekly (after Phase 1 completion)
