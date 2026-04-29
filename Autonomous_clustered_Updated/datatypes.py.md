# datatypes.py

## Purpose

`datatypes.py` defines the core data structures used throughout the autonomous vessel pipeline. It provides type-safe, immutable data classes for sensor readings, map elements, and mission planning entities.

## Key Data Structures

### Sensor Data Types

#### GPSFix
- **Purpose**: Represents GPS position data
- **Fields**:
  - `lat`: Latitude in decimal degrees
  - `lon`: Longitude in decimal degrees
  - `hdop`: Horizontal dilution of precision

#### IMUReading
- **Purpose**: Inertial measurement unit data
- **Fields**:
  - `yaw`: Heading angle in degrees
  - `pitch`: Pitch angle in degrees
  - `roll`: Roll angle in degrees
  - `ax`: Acceleration in X-axis (m/s²)
  - `ay`: Acceleration in Y-axis (m/s²)

#### LidarPoint
- **Purpose**: Individual lidar measurement point
- **Fields**:
  - `r`: Distance from sensor (meters)
  - `theta`: Bearing angle (radians)
  - `z`: Height/elevation (meters, default 0.0)

### Map and Navigation Types

#### WorldCell
- **Purpose**: Represents a single cell in the unified map grid
- **Fields**:
  - `gx`: Grid X coordinate (integer)
  - `gy`: Grid Y coordinate (integer)
  - `cell_type`: Type classification ("DEBRIS", "OBSTACLE", "FREE")
  - `confidence`: Detection confidence score (0.0-1.0)
  - `source`: Sensor source identifier

#### DebrisCluster
- **Purpose**: Represents a clustered group of debris for mission planning
- **Fields**:
  - `cluster_id`: Unique identifier for the cluster
  - `centroid_x`: X coordinate of cluster center (ENU meters)
  - `centroid_y`: Y coordinate of cluster center (ENU meters)
  - `radius`: Approximate cluster radius (meters)
  - `min_x`, `max_x`: Bounding box X coordinates
  - `min_y`, `max_y`: Bounding box Y coordinates
  - `member_cells`: List of WorldCell objects in this cluster
  - `waypoints`: List of (x,y) tuples for collection path
  - `wp_index`: Current waypoint being targeted (0-based)
  - `status`: Mission status ("PENDING", "TRANSIT", "SWEEPING", "DONE")
  - `priority`: Priority score for mission planning
  - `dist_from_vessel`: Distance from vessel to cluster centroid

### Navigation Types

#### Pose
- **Purpose**: Vessel position and orientation
- **Fields**:
  - `x`: East position (ENU meters)
  - `y`: North position (ENU meters)
  - `yaw`: Heading angle (degrees)

#### BoundingBox
- **Purpose**: Rectangular region definition
- **Fields**:
  - `min_x`, `max_x`: X coordinate bounds
  - `min_y`, `max_y`: Y coordinate bounds

## Design Principles

- **Immutability**: Uses `@dataclass(frozen=True)` for thread safety
- **Type Safety**: Full type annotations for IDE support and runtime checking
- **Memory Efficiency**: Compact representation of spatial data
- **Extensibility**: Easy to add new fields without breaking existing code

## Usage in Pipeline

- **Sensor Layer**: IMUReading, GPSFix, LidarPoint for raw sensor data
- **Fusion Layer**: WorldCell for unified map representation
- **Planning Layer**: DebrisCluster for mission planning and execution
- **Navigation Layer**: Pose for vessel state tracking

## Dependencies

- `dataclasses`: For automatic constructor and methods
- `typing`: For type hints and generic types
