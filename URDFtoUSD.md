# URDF to USD Conversion - Product Requirements Document

## Overview

This document provides a comprehensive specification for implementing URDF (Unified Robot Description Format) to USD (Universal Scene Description) conversion functionality. It is designed to enable reimplementation without dependency on NVIDIA Isaac Sim, using alternative parsing libraries, kinematics libraries, and USD APIs.

**Source Reference**: Based on analysis of `isaacsim.asset.importer.urdf` extension.

---

## Table of Contents

1. [Architecture Overview](#architecture-overview)
2. [URDF Parsing Specification](#urdf-parsing-specification)
3. [Data Structures](#data-structures)
4. [Kinematic Chain Building](#kinematic-chain-building)
5. [USD Output Specification](#usd-output-specification)
6. [Coordinate Frame Handling](#coordinate-frame-handling)
7. [Mesh Processing](#mesh-processing)
8. [Physics Schema Mapping](#physics-schema-mapping)
9. [Configuration Options](#configuration-options)
10. [Implementation Guidance](#implementation-guidance)

---

## Architecture Overview

### Pipeline Flow

```
┌─────────────────┐    ┌──────────────────┐    ┌───────────────────┐    ┌─────────────────┐
│  URDF XML File  │───►│  XML Parsing     │───►│  Kinematic Chain  │───►│  USD Generation │
│                 │    │  (tinyxml2)      │    │  Construction     │    │  (pxr/USD API)  │
└─────────────────┘    └──────────────────┘    └───────────────────┘    └─────────────────┘
                              │                        │                        │
                              ▼                        ▼                        ▼
                       UrdfRobot struct         KinematicChain          USD Stage with
                       (links, joints,          (tree structure)        Physics APIs
                        materials)
```

### Component Responsibilities

| Component | Responsibility | IsaacSim Implementation | Alternative Libraries |
|-----------|---------------|------------------------|----------------------|
| XML Parser | Parse URDF XML structure | tinyxml2 | lxml, xml.etree, pugixml |
| Data Model | Store parsed robot data | Custom C++ structs | Python dataclasses, Pydantic |
| Kinematic Builder | Construct joint/link tree | KinematicChain class | urdfpy, yourdfpy, custom |
| USD Emitter | Generate USD primitives | pxr USD C++ API | pxr Python API, USD-core |

---

## URDF Parsing Specification

### Supported URDF Elements

#### Root Element

```xml
<robot name="robot_name">
  <!-- All other elements contained here -->
</robot>
```

**Parsed Attributes:**
- `name` (required): Robot identifier, sanitized to valid USD identifier

---

### Link Elements

```xml
<link name="link_name">
  <inertial>...</inertial>
  <visual>...</visual>
  <collision>...</collision>
</link>
```

#### Inertial Element

```xml
<inertial>
  <origin xyz="x y z" rpy="roll pitch yaw"/>
  <mass value="mass_kg"/>
  <inertia ixx="..." ixy="..." ixz="..." iyy="..." iyz="..." izz="..."/>
</inertial>
```

| Attribute | Type | Required | Default | Description |
|-----------|------|----------|---------|-------------|
| `origin.xyz` | float[3] | No | 0 0 0 | Position of center of mass relative to link frame |
| `origin.rpy` | float[3] | No | 0 0 0 | Orientation (roll, pitch, yaw) in radians |
| `mass.value` | float | No | 0.0 | Mass in kilograms |
| `inertia.ixx/ixy/ixz/iyy/iyz/izz` | float | No | 0.0 | Inertia tensor components (kg*m^2) |

**Implementation Notes:**
- Inertia tensor is symmetric; only 6 unique components needed
- Origin defines pose of inertial frame with origin at center of gravity
- Track whether mass/inertia was explicitly defined (for fallback density calculation)

#### Visual Element

```xml
<visual name="visual_name">
  <origin xyz="x y z" rpy="roll pitch yaw"/>
  <geometry>
    <!-- One of: box, cylinder, sphere, capsule, mesh -->
  </geometry>
  <material name="material_name">
    <color rgba="r g b a"/>
    <texture filename="path/to/texture"/>
  </material>
</visual>
```

Multiple `<visual>` elements allowed per link.

| Attribute | Type | Required | Default |
|-----------|------|----------|---------|
| `name` | string | No | auto-generated |
| `origin.xyz` | float[3] | No | 0 0 0 |
| `origin.rpy` | float[3] | No | 0 0 0 |
| `geometry` | element | Yes | - |
| `material` | element | No | default gray |

#### Collision Element

```xml
<collision name="collision_name">
  <origin xyz="x y z" rpy="roll pitch yaw"/>
  <geometry>...</geometry>
</collision>
```

Multiple `<collision>` elements allowed per link. Same structure as visual but without material.

---

### Geometry Types

#### Box
```xml
<geometry>
  <box size="x y z"/>
</geometry>
```
- `size`: Full dimensions in meters (not half-extents)

#### Cylinder
```xml
<geometry>
  <cylinder radius="r" length="l"/>
</geometry>
```
- `radius`: Radius in meters
- `length`: Height along Z-axis in meters

#### Sphere
```xml
<geometry>
  <sphere radius="r"/>
</geometry>
```

#### Capsule (Custom Extension)
```xml
<geometry>
  <capsule radius="r" length="l"/>
</geometry>
```
- Not standard URDF; common extension
- `length`: Length of cylindrical section (not total height)

#### Mesh
```xml
<geometry>
  <mesh filename="path/to/mesh.stl" scale="sx sy sz"/>
</geometry>
```

| Attribute | Type | Required | Default |
|-----------|------|----------|---------|
| `filename` | string | Yes | - |
| `scale` | float[3] | No | 1 1 1 |

**Supported URI Schemes:**
- Relative paths: `meshes/part.stl`
- Package URIs: `package://robot_description/meshes/part.stl`
- Absolute paths: `/home/user/meshes/part.stl`

**Supported File Formats:**
- STL, OBJ, DAE (Collada), FBX
- USD/USDA/USDC (direct reference)

---

### Joint Elements

```xml
<joint name="joint_name" type="joint_type">
  <parent link="parent_link"/>
  <child link="child_link"/>
  <origin xyz="x y z" rpy="roll pitch yaw"/>
  <axis xyz="ax ay az"/>
  <limit lower="l" upper="u" effort="e" velocity="v"/>
  <dynamics damping="d" friction="f" spring_stiffness="s"/>
  <mimic joint="source_joint" multiplier="m" offset="o"/>
</joint>
```

#### Joint Types

| Type | Description | Limits Required | DOF |
|------|-------------|-----------------|-----|
| `revolute` | Rotation around axis with limits | Yes | 1 |
| `continuous` | Rotation around axis, no limits | No | 1 |
| `prismatic` | Translation along axis with limits | Yes | 1 |
| `fixed` | No motion allowed | No | 0 |
| `floating` | 6-DOF free motion | No | 6 |
| `planar` | Motion in plane perpendicular to axis | No | 3 |
| `spherical` | Ball joint (3-DOF rotation) | No | 3 |

#### Joint Attributes

| Element/Attribute | Type | Required | Default | Description |
|-------------------|------|----------|---------|-------------|
| `name` | string | Yes | - | Joint identifier |
| `type` | enum | Yes | - | Joint type (see above) |
| `parent.link` | string | Yes | - | Parent link name |
| `child.link` | string | Yes | - | Child link name |
| `origin.xyz` | float[3] | No | 0 0 0 | Position of joint in parent frame |
| `origin.rpy` | float[3] | No | 0 0 0 | Orientation of joint in parent frame |
| `axis.xyz` | float[3] | No | 1 0 0 | Rotation/translation axis |
| `limit.lower` | float | Conditional | -FLT_MAX | Lower limit (rad or m) |
| `limit.upper` | float | Conditional | FLT_MAX | Upper limit (rad or m) |
| `limit.effort` | float | Conditional | FLT_MAX | Max force/torque |
| `limit.velocity` | float | Conditional | FLT_MAX | Max velocity |
| `dynamics.damping` | float | No | 0.0 | Damping coefficient |
| `dynamics.friction` | float | No | 0.0 | Friction coefficient |
| `dynamics.spring_stiffness` | float | No | 0.0 | Spring stiffness |

#### Mimic Joint

```xml
<mimic joint="source_joint" multiplier="1.0" offset="0.0"/>
```

Creates coupled joint motion: `this_joint_pos = multiplier * source_joint_pos + offset`

| Attribute | Type | Required | Default |
|-----------|------|----------|---------|
| `joint` | string | Yes | - |
| `multiplier` | float | No | 1.0 |
| `offset` | float | No | 0.0 |

---

### Material Elements

#### Global Material Definition
```xml
<robot name="...">
  <material name="red">
    <color rgba="1.0 0.0 0.0 1.0"/>
  </material>
  <!-- OR -->
  <material name="textured">
    <texture filename="texture.png"/>
  </material>
</robot>
```

#### Inline Material (in visual)
```xml
<visual>
  <material name="">
    <color rgba="0.5 0.5 0.5 1.0"/>
  </material>
</visual>
```

**Material Resolution Order:**
1. If material has a name, look up in global materials
2. If inline color/texture defined, use those
3. Otherwise, use default gray material

---

### Custom Extensions (Isaac Sim Specific)

#### dont_collapse Attribute
```xml
<joint name="sensor_mount" type="fixed" dont_collapse="true">
  ...
</joint>
```
Prevents fixed joint merging even when `mergeFixedJoints` is enabled.

#### Loop Joints (Closed Kinematic Chains)
```xml
<loop_joint name="closure" type="spherical">
  <link1 link="link_a" xyz="0 0 0.1" rpy="0 0 0"/>
  <link2 link="link_b" xyz="0 0 -0.1" rpy="0 0 0"/>
</loop_joint>
```

#### Fixed Frames
```xml
<fixed_frame name="camera_optical">
  <parent link="camera_link"/>
  <origin xyz="0 0 0" rpy="-1.5708 0 -1.5708"/>
</fixed_frame>
```
Creates frame that gets merged into parent link.

#### Sensor Elements

**Camera:**
```xml
<sensor name="camera" type="camera">
  <parent link="camera_link"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>
  <update_rate>30</update_rate>
  <camera>
    <image width="640" height="480" hfov="1.047" near="0.1" far="100"/>
  </camera>
</sensor>
```

**Lidar:**
```xml
<sensor name="lidar" type="ray" update_rate="10" isaac_sim_config="OS1_128.json">
  <parent link="lidar_link"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>
  <ray>
    <horizontal samples="1024" resolution="1" min_angle="-3.14159" max_angle="3.14159"/>
    <vertical samples="128" resolution="1" min_angle="-0.785" max_angle="0.785"/>
  </ray>
</sensor>
```

---

## Data Structures

### Core Structures

```python
@dataclass
class Transform:
    """6-DOF pose representation"""
    position: Vec3  # x, y, z in meters
    rotation: Quat  # w, x, y, z quaternion

@dataclass
class Vec3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

@dataclass
class Quat:
    w: float = 1.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

@dataclass
class UrdfInertia:
    """Symmetric 3x3 inertia tensor"""
    ixx: float = 0.0
    ixy: float = 0.0
    ixz: float = 0.0
    iyy: float = 0.0
    iyz: float = 0.0
    izz: float = 0.0

@dataclass
class UrdfInertial:
    origin: Transform = field(default_factory=Transform)
    mass: float = 0.0
    inertia: UrdfInertia = field(default_factory=UrdfInertia)
    has_origin: bool = False
    has_mass: bool = False
    has_inertia: bool = False

@dataclass
class UrdfColor:
    r: float = -1.0  # -1 indicates undefined
    g: float = -1.0
    b: float = -1.0
    a: float = 1.0

@dataclass
class UrdfMaterial:
    name: str = ""
    color: UrdfColor = field(default_factory=UrdfColor)
    texture_file_path: str = ""

@dataclass
class UrdfGeometry:
    type: GeometryType
    # Box dimensions
    size_x: float = 0.0
    size_y: float = 0.0
    size_z: float = 0.0
    # Cylinder/Capsule/Sphere
    radius: float = 0.0
    length: float = 0.0
    # Mesh
    mesh_file_path: str = ""
    scale_x: float = 1.0
    scale_y: float = 1.0
    scale_z: float = 1.0

class GeometryType(Enum):
    BOX = 0
    CYLINDER = 1
    CAPSULE = 2
    SPHERE = 3
    MESH = 4

@dataclass
class UrdfVisual:
    name: str = ""
    origin: Transform = field(default_factory=Transform)
    geometry: UrdfGeometry = None
    material: UrdfMaterial = field(default_factory=UrdfMaterial)

@dataclass
class UrdfCollision:
    name: str = ""
    origin: Transform = field(default_factory=Transform)
    geometry: UrdfGeometry = None

@dataclass
class UrdfAxis:
    x: float = 1.0
    y: float = 0.0
    z: float = 0.0

@dataclass
class UrdfDynamics:
    damping: float = 0.0
    friction: float = 0.0
    stiffness: float = 0.0

@dataclass
class UrdfLimit:
    lower: float = -float('inf')
    upper: float = float('inf')
    effort: float = float('inf')
    velocity: float = float('inf')

@dataclass
class UrdfJointMimic:
    joint: str = ""
    multiplier: float = 1.0
    offset: float = 0.0

class JointType(Enum):
    REVOLUTE = 0
    CONTINUOUS = 1
    PRISMATIC = 2
    FIXED = 3
    FLOATING = 4
    PLANAR = 5
    SPHERICAL = 6

class DriveTargetType(Enum):
    NONE = 0
    POSITION = 1
    VELOCITY = 2

class DriveType(Enum):
    ACCELERATION = 0
    FORCE = 2

@dataclass
class UrdfJointDrive:
    target: float = 0.0
    strength: float = 0.0
    damping: float = 0.0
    target_type: DriveTargetType = DriveTargetType.POSITION
    drive_type: DriveType = DriveType.ACCELERATION
    natural_frequency: float = 25.0
    damping_ratio: float = 0.005

@dataclass
class UrdfJoint:
    name: str = ""
    type: JointType = JointType.FIXED
    origin: Transform = field(default_factory=Transform)
    parent_link_name: str = ""
    child_link_name: str = ""
    axis: UrdfAxis = field(default_factory=UrdfAxis)
    dynamics: UrdfDynamics = field(default_factory=UrdfDynamics)
    limit: UrdfLimit = field(default_factory=UrdfLimit)
    drive: UrdfJointDrive = field(default_factory=UrdfJointDrive)
    mimic: UrdfJointMimic = field(default_factory=UrdfJointMimic)
    mimic_children: Dict[str, float] = field(default_factory=dict)
    dont_collapse: bool = False
    natural_stiffness: float = 0.0
    joint_inertia: float = 0.0
    parent_joint: str = ""
    children_joints: List[str] = field(default_factory=list)

@dataclass
class UrdfLink:
    name: str = ""
    inertial: UrdfInertial = field(default_factory=UrdfInertial)
    visuals: List[UrdfVisual] = field(default_factory=list)
    collisions: List[UrdfCollision] = field(default_factory=list)
    merged_children: Dict[str, Transform] = field(default_factory=dict)
    cameras: List[UrdfCamera] = field(default_factory=list)
    lidars: List[UrdfRay] = field(default_factory=list)
    parent_link: str = ""
    children_links: List[str] = field(default_factory=list)

@dataclass
class UrdfLoopJoint:
    name: str = ""
    type: JointType = JointType.SPHERICAL
    link_names: Tuple[str, str] = ("", "")
    link_poses: Tuple[Transform, Transform] = (Transform(), Transform())

@dataclass
class UrdfRobot:
    name: str = ""
    root_link: str = ""
    urdf_path: str = ""
    asset_root: str = ""
    links: Dict[str, UrdfLink] = field(default_factory=dict)
    joints: Dict[str, UrdfJoint] = field(default_factory=dict)
    loop_joints: Dict[str, UrdfLoopJoint] = field(default_factory=dict)
    materials: Dict[str, UrdfMaterial] = field(default_factory=dict)
```

---

## Kinematic Chain Building

### Algorithm

The kinematic chain is built by finding the root link and recursively constructing a tree:

```python
class KinematicNode:
    def __init__(self, link_name: str, parent_joint_name: str = ""):
        self.link_name = link_name
        self.parent_joint_name = parent_joint_name
        self.children: List[KinematicNode] = []

def build_kinematic_chain(robot: UrdfRobot) -> KinematicNode:
    """
    Build kinematic tree from parsed URDF robot.

    Algorithm:
    1. Handle degenerate cases (no joints, single link)
    2. Find root link (link that is never a child in any joint)
    3. Recursively build tree from root
    """

    # Step 1: Handle degenerate cases
    if not robot.joints:
        if not robot.links:
            raise ValueError("URDF robot is empty")
        elif len(robot.links) == 1:
            return KinematicNode(list(robot.links.keys())[0], "")
        else:
            raise ValueError("Multiple disconnected links without joints")

    # Step 2: Find root link
    child_links = {j.child_link_name for j in robot.joints.values()}
    root_link = None
    for link_name in robot.links:
        if link_name not in child_links:
            root_link = link_name
            break

    if root_link is None:
        raise ValueError("Could not find root link")

    # Step 3: Build tree recursively
    root_node = KinematicNode(root_link, "")
    build_children(root_node, robot)
    return root_node

def build_children(parent_node: KinematicNode, robot: UrdfRobot):
    """Recursively add child nodes to parent."""
    for joint_name, joint in robot.joints.items():
        if joint.parent_link_name == parent_node.link_name:
            child_node = KinematicNode(joint.child_link_name, joint_name)
            parent_node.children.append(child_node)

    for child in parent_node.children:
        build_children(child, robot)
```

### Joint Tree Population

After building the kinematic chain, populate parent/child relationships on joints:

```python
def populate_joint_tree(robot: UrdfRobot):
    """
    Populate parent_joint and children_joints fields on all joints.
    Also computes equivalent joint inertias for drive tuning.
    """
    # Map child link name -> joint name
    joint_child_map = {j.child_link_name: j.name for j in robot.joints.values()}

    for joint in robot.joints.values():
        # Find parent joint (joint whose child is this joint's parent link)
        parent_joint_name = joint_child_map.get(joint.parent_link_name, "")
        joint.parent_joint = parent_joint_name

        if parent_joint_name:
            robot.joints[parent_joint_name].children_joints.append(joint.name)

    # Compute joint inertias for drive configuration
    for joint in robot.joints.values():
        joint.joint_inertia = compute_equivalent_inertia(robot, joint.name)
```

### Equivalent Inertia Computation

For drive tuning, compute the equivalent inertia seen by each joint:

```python
def compute_equivalent_inertia(robot: UrdfRobot, joint_name: str) -> float:
    """
    Compute equivalent inertia for a joint by accumulating inertias
    from links on both sides of the joint.

    Uses parallel axis theorem to transform inertias to joint frame.
    Returns: m1 * m2 / (m1 + m2) where m1, m2 are accumulated inertia magnitudes
    """
    backward_inertia = accumulate_inertia_backward(robot, joint_name)
    forward_inertia = accumulate_inertia_forward(robot, joint_name)

    m1 = matrix_l2_magnitude(backward_inertia)
    m2 = matrix_l2_magnitude(forward_inertia)

    if m1 + m2 > 0:
        return m1 * m2 / (m1 + m2)
    return 0.0
```

---

## USD Output Specification

### Stage Layer Structure

The importer creates a multi-layer USD stage for organization:

```
Stage (composite)
├── base_stage     - Visual geometry, materials, transforms
├── physics_stage  - Physics bodies, joints, articulation APIs
├── robot_stage    - Robot schema and relationships
└── sensor_stage   - Camera and lidar sensors
```

### Prim Hierarchy

```
/<RobotName> (UsdGeomXform + RobotAPI)
│
├── /Looks/ (Scope)
│   ├── /material_<name> (UsdShadeMaterial)
│   │   └── /Shader (UsdShadeShader - OmniPBR)
│   └── ...
│
├── /<LinkName1> (UsdGeomXform + RigidBodyAPI + MassAPI + LinkAPI)
│   ├── /visuals (UsdGeomXform, instanceable)
│   │   └── [references /visuals/<LinkName1>]
│   ├── /collisions (UsdGeomXform, instanceable)
│   │   └── [references /colliders/<LinkName1>]
│   ├── /<CameraName> (UsdGeomCamera)
│   └── /<LidarName> (UsdGeomCamera + IsaacRtxLidarSensorAPI)
│
├── /<LinkName2> ...
│
├── /joints/ (Scope)
│   ├── /<JointName1> (UsdPhysicsRevoluteJoint/PrismaticJoint/FixedJoint)
│   ├── /<JointName2> ...
│   └── /root_joint (UsdPhysicsFixedJoint, if fixBase=true)
│
└── /loop_joints/ (Scope, if any)
    └── /<LoopJointName> (UsdPhysicsSphericalJoint)

/visuals/ (Scope, hidden)
├── /<LinkName1>/
│   └── /<mesh_0>, /<mesh_1>, ...
└── ...

/colliders/ (Scope, hidden)
├── /<LinkName1>/
│   └── /<mesh_0>, /<mesh_1>, ...
└── ...

/meshes/ (Scope, hidden)
└── [Imported mesh references]
```

### Transform Operations

All transforms use double precision with the following XformOp order:

```python
xform.ClearXformOpOrder()
xform.AddTranslateOp(UsdGeomXformOp.PrecisionDouble).Set(position * distance_scale)
xform.AddOrientOp(UsdGeomXformOp.PrecisionDouble).Set(quaternion)
xform.AddScaleOp(UsdGeomXformOp.PrecisionDouble).Set(scale)
```

---

## Coordinate Frame Handling

### Frame Hierarchy

```
World Frame (identity, assumed)
    │
    └── Root Link Frame
            │
            ├── joint.origin ──► Child Link Frame
            │                         │
            │                         ├── visual.origin ──► Visual Geometry Frame
            │                         ├── collision.origin ──► Collision Geometry Frame
            │                         ├── inertial.origin ──► Inertial Frame (at CoM)
            │                         └── sensor.origin ──► Sensor Frame
            │
            └── joint.origin ──► Another Child Link ...
```

### RPY to Quaternion Conversion

URDF uses roll-pitch-yaw (RPY) angles in radians with ZYX Euler convention:

```python
def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Quat:
    """
    Convert roll-pitch-yaw angles to quaternion.
    Uses ZYX Euler convention (yaw around Z, pitch around Y', roll around X'')
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    return Quat(
        w = cr * cp * cy + sr * sp * sy,
        x = sr * cp * cy - cr * sp * sy,
        y = cr * sp * cy + sr * cp * sy,
        z = cr * cp * sy - sr * sp * cy
    )
```

### Pose Accumulation

When traversing the kinematic chain, accumulate poses:

```python
def compute_link_world_pose(robot: UrdfRobot, link_name: str) -> Transform:
    """Compute world pose of a link by traversing from root."""
    pose = Transform()  # Identity

    # Traverse from root to this link
    path = get_path_to_link(robot, link_name)
    for joint_name in path:
        joint = robot.joints[joint_name]
        pose = pose * joint.origin  # Compose transforms

    return pose
```

### Distance Scaling

All positions and dimensions are scaled by `distance_scale`:
- Default: 1.0 (meters)
- For cm-based URDFs: 100.0

Apply scaling to:
- Link positions
- Joint positions
- Geometry dimensions
- Inertia tensors (scale by distance_scale^2)
- Joint limits (prismatic only)

---

## Mesh Processing

### Path Resolution

```python
def resolve_mesh_path(asset_root: str, urdf_path: str, mesh_uri: str) -> str:
    """
    Resolve mesh file path from URI.

    Supported schemes:
    - package://package_name/path → Look in asset_root/package_name/path
    - file:///absolute/path → Use absolute path
    - relative/path → Relative to URDF file location
    """
    if mesh_uri.startswith("package://"):
        # Remove package:// prefix
        path = mesh_uri[len("package://"):]
        return os.path.join(asset_root, path)
    elif mesh_uri.startswith("file://"):
        return mesh_uri[len("file://"):]
    else:
        # Relative to URDF
        urdf_dir = os.path.dirname(urdf_path)
        return os.path.join(asset_root, urdf_dir, mesh_uri)
```

### Mesh Import Strategy

1. **USD files** (.usd, .usda, .usdc): Add as external reference
2. **Other formats** (STL, OBJ, DAE, FBX): Import and convert to USD

```python
def add_mesh(stage, geometry, mesh_name, origin, distance_scale):
    """Add mesh geometry to stage."""

    xform = UsdGeom.Xform.Define(stage, mesh_name)
    set_transform(xform, origin, distance_scale, geometry.scale)

    if geometry.type == GeometryType.MESH:
        if is_usd_file(geometry.mesh_file_path):
            # Add external reference
            xform.GetPrim().GetReferences().AddReference(geometry.mesh_file_path)
        else:
            # Import mesh to internal path, then reference
            internal_path = import_mesh(stage, geometry.mesh_file_path)
            xform.GetPrim().GetReferences().AddInternalReference(internal_path)

    elif geometry.type == GeometryType.SPHERE:
        sphere = UsdGeom.Sphere.Define(stage, f"{mesh_name}/sphere")
        sphere.GetRadiusAttr().Set(geometry.radius * distance_scale)

    elif geometry.type == GeometryType.BOX:
        cube = UsdGeom.Cube.Define(stage, f"{mesh_name}/box")
        cube.GetSizeAttr().Set(1.0)  # Unit cube, scaled via xform

    elif geometry.type == GeometryType.CYLINDER:
        cylinder = UsdGeom.Cylinder.Define(stage, f"{mesh_name}/cylinder")
        cylinder.GetAxisAttr().Set("Z")
        cylinder.GetHeightAttr().Set(geometry.length * distance_scale)
        cylinder.GetRadiusAttr().Set(geometry.radius * distance_scale)

    elif geometry.type == GeometryType.CAPSULE:
        capsule = UsdGeom.Capsule.Define(stage, f"{mesh_name}/capsule")
        capsule.GetAxisAttr().Set("Z")
        capsule.GetHeightAttr().Set(geometry.length * distance_scale)
        capsule.GetRadiusAttr().Set(geometry.radius * distance_scale)
```

### Scale Handling

For different geometry types:

| Type | Scale Applied To |
|------|------------------|
| BOX | UsdGeomXform scale = (size_x, size_y, size_z) |
| SPHERE | Radius attribute directly |
| CYLINDER | Height and radius attributes directly |
| CAPSULE | Height and radius attributes directly |
| MESH | UsdGeomXform scale = (scale_x, scale_y, scale_z) |

---

## Physics Schema Mapping

### Link → Rigid Body

```python
def create_rigid_body(stage, link: UrdfLink, world_pose: Transform, config):
    """Create USD prim with physics APIs for a link."""

    # Create Xform prim
    link_prim = UsdGeom.Xform.Define(stage, f"/{robot_name}/{link.name}")
    set_transform(link_prim, world_pose, config.distance_scale)

    # Apply RigidBodyAPI
    UsdPhysics.RigidBodyAPI.Apply(link_prim.GetPrim())

    # Apply MassAPI
    mass_api = UsdPhysics.MassAPI.Apply(link_prim.GetPrim())

    if link.inertial.has_mass:
        mass_api.CreateMassAttr().Set(link.inertial.mass)
    elif config.density > 0:
        mass_api.CreateDensityAttr().Set(config.density)

    if link.inertial.has_inertia and config.import_inertia_tensor:
        # Diagonalize inertia tensor
        diagonal, principal_axes = diagonalize_inertia(link.inertial.inertia)

        # Scale for units (inertia scales with distance^2)
        scale_sq = config.distance_scale ** 2
        mass_api.CreateDiagonalInertiaAttr().Set(
            Gf.Vec3f(diagonal) * scale_sq
        )
        mass_api.CreatePrincipalAxesAttr().Set(principal_axes)

    if link.inertial.has_origin:
        # Set center of mass offset
        mass_api.CreateCenterOfMassAttr().Set(
            Gf.Vec3f(link.inertial.origin.position) * config.distance_scale
        )
```

### Joint Mapping

#### Revolute/Continuous Joint

```python
def create_revolute_joint(stage, joint: UrdfJoint, config):
    joint_prim = UsdPhysics.RevoluteJoint.Define(
        stage, f"/{robot_name}/joints/{joint.name}"
    )

    # Set axis (X, Y, or Z)
    axis, axis_rotation = get_aligned_axis(joint.axis)
    joint_prim.CreateAxisAttr().Set(axis)

    # Set bodies
    joint_prim.CreateBody0Rel().SetTargets([f"/{robot_name}/{joint.parent_link_name}"])
    joint_prim.CreateBody1Rel().SetTargets([f"/{robot_name}/{joint.child_link_name}"])

    # Set local transforms
    local_pos0 = joint.origin.position * config.distance_scale
    local_rot0 = joint.origin.rotation * axis_rotation

    joint_prim.CreateLocalPos0Attr().Set(Gf.Vec3f(local_pos0))
    joint_prim.CreateLocalRot0Attr().Set(Gf.Quatf(local_rot0))
    joint_prim.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    joint_prim.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0) * axis_rotation)

    # Set limits (degrees for USD revolute joints)
    if joint.type == JointType.REVOLUTE:
        joint_prim.CreateLowerLimitAttr().Set(math.degrees(joint.limit.lower))
        joint_prim.CreateUpperLimitAttr().Set(math.degrees(joint.limit.upper))
    # Continuous joints have no limits (or ±FLT_MAX)

    # Configure drive
    configure_drive(joint_prim, joint, config)

    # Set friction
    physx_joint = PhysxSchema.PhysxJointAPI.Apply(joint_prim.GetPrim())
    if joint.dynamics.friction > 0:
        physx_joint.CreateJointFrictionAttr().Set(joint.dynamics.friction)
```

#### Prismatic Joint

```python
def create_prismatic_joint(stage, joint: UrdfJoint, config):
    joint_prim = UsdPhysics.PrismaticJoint.Define(
        stage, f"/{robot_name}/joints/{joint.name}"
    )

    # Similar to revolute, but limits in meters
    joint_prim.CreateLowerLimitAttr().Set(joint.limit.lower * config.distance_scale)
    joint_prim.CreateUpperLimitAttr().Set(joint.limit.upper * config.distance_scale)

    # ... rest similar to revolute
```

#### Fixed Joint

```python
def create_fixed_joint(stage, joint: UrdfJoint, config):
    if config.merge_fixed_joints and not joint.dont_collapse:
        return  # Skip, merge into parent

    joint_prim = UsdPhysics.FixedJoint.Define(
        stage, f"/{robot_name}/joints/{joint.name}"
    )
    # Set bodies and transforms only, no limits or drives
```

### Joint Axis Alignment

USD physics joints require axis-aligned DOFs (X, Y, or Z). Handle arbitrary axes:

```python
def get_aligned_axis(urdf_axis: UrdfAxis) -> Tuple[str, Quat]:
    """
    Return USD axis name and rotation to align URDF axis.

    Returns:
        axis_name: "X", "Y", or "Z"
        rotation: Quaternion to apply to align arbitrary axis to primary axis
    """
    axis_vec = Vec3(urdf_axis.x, urdf_axis.y, urdf_axis.z)
    axis_vec = normalize(axis_vec)

    primary_axes = [
        ("X", Vec3(1, 0, 0)),
        ("Y", Vec3(0, 1, 0)),
        ("Z", Vec3(0, 0, 1)),
    ]

    for name, primary in primary_axes:
        dot = abs(dot_product(axis_vec, primary))
        if dot > 0.99999:  # Nearly aligned
            if dot_product(axis_vec, primary) < 0:
                # Flipped, need 180-degree rotation
                return name, axis_angle_to_quat(perpendicular(primary), math.pi)
            return name, Quat()  # Identity

    # Not axis-aligned, need rotation
    # Align to X axis by default
    rotation_axis = cross_product(Vec3(1, 0, 0), axis_vec)
    rotation_angle = math.acos(axis_vec.x)
    return "X", axis_angle_to_quat(rotation_axis, rotation_angle)
```

### Drive Configuration

```python
def configure_drive(joint_prim, joint: UrdfJoint, config):
    """Configure joint drive (actuation)."""

    # Determine drive axis token
    is_linear = joint.type == JointType.PRISMATIC
    axis_token = "linear" if is_linear else "angular"

    drive_api = UsdPhysics.DriveAPI.Apply(joint_prim.GetPrim(), axis_token)

    # Set max force/effort
    effort = joint.limit.effort
    if effort < float('inf'):
        if is_linear:
            effort *= config.distance_scale
        else:
            effort *= config.distance_scale ** 2
        drive_api.CreateMaxForceAttr().Set(effort)

    # Set drive type
    if joint.drive.drive_type == DriveType.FORCE:
        drive_api.CreateTypeAttr().Set("force")
    else:
        drive_api.CreateTypeAttr().Set("acceleration")

    # Set target and gains based on target type
    if joint.drive.target_type == DriveTargetType.POSITION:
        drive_api.CreateTargetPositionAttr().Set(joint.drive.target)
        drive_api.CreateStiffnessAttr().Set(joint.drive.strength)
        drive_api.CreateDampingAttr().Set(joint.drive.damping)
    elif joint.drive.target_type == DriveTargetType.VELOCITY:
        drive_api.CreateTargetVelocityAttr().Set(joint.drive.target)
        drive_api.CreateStiffnessAttr().Set(0.0)
        drive_api.CreateDampingAttr().Set(joint.drive.strength)
    else:  # NONE
        drive_api.CreateStiffnessAttr().Set(joint.dynamics.stiffness)
        drive_api.CreateDampingAttr().Set(joint.dynamics.damping)
```

### Mimic Joint Configuration

```python
def configure_mimic(joint_prim, joint: UrdfJoint, stage, config):
    """Configure mimic joint using PhysX tendons."""
    if not joint.mimic.joint:
        return

    # Find axis token
    axis = get_joint_axis_token(joint)

    mimic_api = PhysxSchema.PhysxMimicJointAPI.Apply(joint_prim.GetPrim(), axis)

    # Negative gearing because PhysX mimic works oppositely
    mimic_api.GetGearingAttr().Set(-joint.mimic.multiplier)
    mimic_api.GetOffsetAttr().Set(joint.mimic.offset)

    # Set natural frequency and damping ratio
    joint_prim.GetPrim().CreateAttribute(
        f"physxMimicJoint:{axis}:naturalFrequency", Sdf.ValueTypeNames.Float
    ).Set(joint.drive.natural_frequency)

    joint_prim.GetPrim().CreateAttribute(
        f"physxMimicJoint:{axis}:dampingRatio", Sdf.ValueTypeNames.Float
    ).Set(joint.drive.damping_ratio)

    # Link to source joint
    source_prim = find_joint_prim(stage, joint.mimic.joint)
    mimic_api.GetReferenceJointRel().AddTarget(source_prim.GetPath())

    # Compute mimic joint limits from source
    source_limits = get_joint_limits(source_prim)
    margin = 0.2 * (source_limits.upper - source_limits.lower)

    lb = joint.mimic.multiplier * (source_limits.lower - margin)
    ub = joint.mimic.multiplier * (source_limits.upper + margin)

    joint_prim.CreateLowerLimitAttr().Set(min(lb, ub))
    joint_prim.CreateUpperLimitAttr().Set(max(lb, ub))
```

### Articulation Root

```python
def create_articulation_root(stage, robot_name: str, root_link: str, config):
    """Create articulation root for physics simulation."""

    if config.fix_base:
        # Create fixed joint anchoring to world
        root_joint = UsdPhysics.FixedJoint.Define(
            stage, f"/{robot_name}/root_joint"
        )
        root_joint.CreateBody1Rel().SetTargets([f"/{robot_name}/{root_link}"])

        # Apply articulation API to root joint
        root_prim = root_joint.GetPrim()
    else:
        # Apply to root link directly
        root_prim = stage.GetPrimAtPath(f"/{robot_name}/{root_link}")

    UsdPhysics.ArticulationRootAPI.Apply(root_prim)

    physx_artic = PhysxSchema.PhysxArticulationAPI.Apply(root_prim)
    physx_artic.CreateEnabledSelfCollisionsAttr().Set(config.self_collision)
    physx_artic.CreateSolverPositionIterationCountAttr().Set(32)
    physx_artic.CreateSolverVelocityIterationCountAttr().Set(1)
```

### Collision Configuration

```python
def create_collision(stage, collision: UrdfCollision, link_path: str, config):
    """Create collision geometry with physics API."""

    collision_prim = add_mesh(
        stage, collision.geometry,
        f"{link_path}/collisions/{collision.name}",
        collision.origin, config.distance_scale
    )

    # Apply collision API
    for child in collision_prim.GetChildren():
        UsdPhysics.CollisionAPI.Apply(child)

        if collision.geometry.type == GeometryType.MESH:
            mesh_collision = UsdPhysics.MeshCollisionAPI.Apply(child)

            if config.convex_decomp:
                mesh_collision.CreateApproximationAttr().Set("convexDecomposition")
            else:
                mesh_collision.CreateApproximationAttr().Set("convexHull")
```

### Loop Joints

```python
def create_loop_joint(stage, loop_joint: UrdfLoopJoint, robot_name: str, config):
    """Create spherical joint for closed kinematic chain."""

    joint_prim = UsdPhysics.SphericalJoint.Define(
        stage, f"/{robot_name}/loop_joints/{loop_joint.name}"
    )

    joint_prim.CreateBody0Rel().SetTargets(
        [f"/{robot_name}/{loop_joint.link_names[0]}"]
    )
    joint_prim.CreateBody1Rel().SetTargets(
        [f"/{robot_name}/{loop_joint.link_names[1]}"]
    )

    for i, pose in enumerate(loop_joint.link_poses):
        pos_attr = f"LocalPos{i}"
        rot_attr = f"LocalRot{i}"

        getattr(joint_prim, f"Create{pos_attr}Attr")().Set(
            Gf.Vec3f(pose.position) * config.distance_scale
        )
        getattr(joint_prim, f"Create{rot_attr}Attr")().Set(
            Gf.Quatf(pose.rotation)
        )

    # Exclude from articulation (separate from main tree)
    joint_prim.CreateExcludeFromArticulationAttr().Set(True)
```

---

## Configuration Options

### ImportConfig Structure

| Option | Type | Default | Description |
|--------|------|---------|-------------|
| `merge_fixed_joints` | bool | True | Merge links connected by fixed joints into parent |
| `replace_cylinders_with_capsules` | bool | False | Replace cylinder collision shapes with capsules |
| `convex_decomp` | bool | False | Use convex decomposition for mesh collisions |
| `import_inertia_tensor` | bool | True | Import inertia tensor from URDF |
| `fix_base` | bool | True | Fix robot base to world with fixed joint |
| `self_collision` | bool | False | Enable self-collision detection |
| `density` | float | 0.0 | Default density (kg/m^3) when mass not specified |
| `default_drive_type` | enum | POSITION | Default joint drive mode |
| `default_drive_strength` | float | 1000.0 | Default drive stiffness |
| `default_position_drive_damping` | float | 100.0 | Default position drive damping |
| `distance_scale` | float | 1.0 | Unit scale (1.0=meters, 100.0=cm) |
| `up_vector` | Vec3 | (0,0,1) | Up direction in world frame |
| `create_physics_scene` | bool | False | Create UsdPhysicsScene if none exists |
| `make_default_prim` | bool | False | Set robot as stage default prim |
| `subdivision_scheme` | enum | BILINEAR | Normal subdivision scheme for meshes |
| `collision_from_visuals` | bool | False | Generate collision from visual meshes |
| `parse_mimic` | bool | True | Parse and implement mimic joint relationships |
| `override_joint_dynamics` | bool | False | Use default values for all joint dynamics |

### Configuration Examples

**Basic Import (Default):**
```python
config = ImportConfig()
# Results in fixed-base robot with merged fixed joints
```

**Mobile Robot:**
```python
config = ImportConfig()
config.fix_base = False
config.merge_fixed_joints = False
config.self_collision = True
```

**High-Fidelity Physics:**
```python
config = ImportConfig()
config.convex_decomp = True
config.import_inertia_tensor = True
config.self_collision = True
```

**Centimeter-Based URDF:**
```python
config = ImportConfig()
config.distance_scale = 100.0  # Convert cm to m
```

---

## Implementation Guidance

### Recommended Libraries

#### Python Implementation

| Component | Recommended Library | Alternatives |
|-----------|-------------------|--------------|
| XML Parsing | `lxml` | `xml.etree.ElementTree` |
| URDF Parsing | `urdfpy`, `yourdfpy` | Custom implementation |
| USD Generation | `pxr` (from USD-core) | `omni.usd` (Omniverse) |
| Math | `numpy` | `scipy` |
| Dataclasses | `dataclasses`, `pydantic` | `attrs` |

#### C++ Implementation

| Component | Recommended Library | Alternatives |
|-----------|-------------------|--------------|
| XML Parsing | `tinyxml2` | `pugixml`, `rapidxml` |
| USD Generation | `pxr` (USD C++ API) | - |
| Math | `Eigen` | `glm` |

### Key Implementation Steps

1. **Parse URDF**
   - Load XML file
   - Parse materials, links, joints in order
   - Validate required elements
   - Sanitize names for USD compatibility

2. **Build Kinematic Chain**
   - Find root link
   - Construct tree recursively
   - Populate parent/child relationships
   - Compute joint inertias

3. **Post-Process**
   - Merge fixed joints (if configured)
   - Generate collision from visuals (if configured)
   - Resolve mesh paths

4. **Generate USD**
   - Create stage and layers
   - Add materials
   - Traverse kinematic tree
   - Create links with physics APIs
   - Create joints with drives
   - Configure articulation root
   - Add sensors

### Name Sanitization

URDF names may contain characters invalid in USD paths:

```python
def make_valid_usd_identifier(name: str) -> str:
    """Convert URDF name to valid USD identifier."""
    # Replace invalid characters with underscores
    result = re.sub(r'[^a-zA-Z0-9_]', '_', name)

    # Ensure doesn't start with number
    if result and result[0].isdigit():
        result = '_' + result

    return result
```

### Error Handling

Handle these common issues:
- Missing required elements (parent/child links, geometry)
- Invalid joint types
- Circular references in kinematic chain
- Missing mesh files
- Invalid inertia tensors (non-positive definite)

### Testing Recommendations

1. **Unit Tests**
   - Parse individual URDF elements
   - Transform conversions (RPY ↔ quaternion)
   - Kinematic chain building

2. **Integration Tests**
   - Import standard robot URDFs (Franka, UR5, etc.)
   - Verify USD structure matches expected hierarchy
   - Validate physics properties

3. **Visual Tests**
   - Open imported USD in viewer
   - Verify visual appearance matches original
   - Check collision shapes

---

## Appendix A: USD Physics Schema Reference

### Core Schemas

| Schema | Purpose |
|--------|---------|
| `UsdPhysicsRigidBodyAPI` | Makes prim a dynamic rigid body |
| `UsdPhysicsMassAPI` | Mass and inertia properties |
| `UsdPhysicsCollisionAPI` | Makes prim a collision shape |
| `UsdPhysicsMeshCollisionAPI` | Mesh collision approximation settings |
| `UsdPhysicsArticulationRootAPI` | Marks articulation root |
| `UsdPhysicsJoint` | Base joint class |
| `UsdPhysicsRevoluteJoint` | Rotational joint |
| `UsdPhysicsPrismaticJoint` | Linear joint |
| `UsdPhysicsFixedJoint` | Rigid connection |
| `UsdPhysicsSphericalJoint` | Ball joint |
| `UsdPhysicsDriveAPI` | Joint actuation |
| `UsdPhysicsLimitAPI` | Joint limits |
| `UsdPhysicsCollisionGroup` | Collision filtering |

### PhysX Schemas (NVIDIA Extension)

| Schema | Purpose |
|--------|---------|
| `PhysxSchemaPhysxArticulationAPI` | Articulation settings |
| `PhysxSchemaPhysxJointAPI` | Extended joint properties |
| `PhysxSchemaPhysxMimicJointAPI` | Mimic joint (tendon) |
| `PhysxSchemaJointStateAPI` | Joint state tracking |
| `PhysxSchemaPhysxCollisionAPI` | Extended collision properties |
| `PhysxSchemaPhysxSceneAPI` | Scene simulation settings |

---

## Appendix B: Sample URDF

```xml
<?xml version="1.0"?>
<robot name="simple_arm">

  <material name="blue">
    <color rgba="0.0 0.0 1.0 1.0"/>
  </material>

  <link name="base_link">
    <inertial>
      <mass value="10.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
    <visual>
      <geometry>
        <cylinder radius="0.1" length="0.05"/>
      </geometry>
      <material name="blue"/>
    </visual>
    <collision>
      <geometry>
        <cylinder radius="0.1" length="0.05"/>
      </geometry>
    </collision>
  </link>

  <link name="link_1">
    <inertial>
      <origin xyz="0 0 0.25"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.001"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0.25"/>
      <geometry>
        <box size="0.05 0.05 0.5"/>
      </geometry>
      <material name="blue"/>
    </visual>
    <collision>
      <origin xyz="0 0 0.25"/>
      <geometry>
        <box size="0.05 0.05 0.5"/>
      </geometry>
    </collision>
  </link>

  <joint name="joint_1" type="revolute">
    <parent link="base_link"/>
    <child link="link_1"/>
    <origin xyz="0 0 0.025" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14159" upper="3.14159" effort="100" velocity="1.0"/>
    <dynamics damping="0.1" friction="0.0"/>
  </joint>

</robot>
```

---

## Appendix C: Expected USD Output (Simplified)

```usda
#usda 1.0
(
    defaultPrim = "simple_arm"
    upAxis = "Z"
)

def Xform "simple_arm" (
    prepend apiSchemas = ["RobotAPI"]
)
{
    def Scope "Looks"
    {
        def Material "material_blue"
        {
            def Shader "Shader"
            {
                uniform token info:id = "OmniPBR"
                color3f inputs:diffuse_color_constant = (0, 0, 1)
            }
        }
    }

    def Xform "base_link" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "LinkAPI"]
    )
    {
        float physics:mass = 10.0
        float3 physics:diagonalInertia = (0.1, 0.1, 0.1)

        def Xform "visuals"
        {
            # References visual geometry
        }

        def Xform "collisions"
        {
            # References collision geometry with CollisionAPI
        }
    }

    def Xform "link_1" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "LinkAPI"]
    )
    {
        double3 xformOp:translate = (0, 0, 0.025)
        float physics:mass = 1.0
        float3 physics:centerOfMass = (0, 0, 0.25)
        # ...
    }

    def Scope "joints"
    {
        def PhysicsRevoluteJoint "joint_1" (
            prepend apiSchemas = ["PhysicsDriveAPI:angular"]
        )
        {
            rel physics:body0 = </simple_arm/base_link>
            rel physics:body1 = </simple_arm/link_1>
            float3 physics:localPos0 = (0, 0, 0.025)
            quatf physics:localRot0 = (1, 0, 0, 0)
            float3 physics:localPos1 = (0, 0, 0)
            quatf physics:localRot1 = (1, 0, 0, 0)
            token physics:axis = "Z"
            float physics:lowerLimit = -180
            float physics:upperLimit = 180
            float drive:angular:physics:damping = 0.1
            float drive:angular:physics:stiffness = 1000
        }

        def PhysicsFixedJoint "root_joint" (
            prepend apiSchemas = ["PhysicsArticulationRootAPI", "PhysxArticulationAPI"]
        )
        {
            rel physics:body1 = </simple_arm/base_link>
            bool physxArticulation:enabledSelfCollisions = 0
        }
    }
}
```

---

## Document Revision History

| Version | Date | Author | Changes |
|---------|------|--------|---------|
| 1.0 | 2025-01-20 | Claude | Initial comprehensive PRD based on IsaacSim analysis |
