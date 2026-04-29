# costmap_builder.py

## Purpose

`costmap_builder.py` processes LiDAR point cloud data to create an obstacle occupancy grid for navigation. It converts raw sensor measurements into a spatial representation of obstacles, with temporal filtering and safety inflation to ensure reliable path planning.

## Core Algorithm

### LiDAR Processing Pipeline
1. **Polar to Cartesian**: Convert vessel-relative polar coordinates to ENU world frame
2. **Height Filtering**: Ignore low returns (likely waves) using z-threshold
3. **Grid Mapping**: Snap points to discrete grid cells
4. **Confidence Accumulation**: Build evidence over multiple frames
5. **Obstacle Inflation**: Expand confirmed obstacles for safety
6. **Temporal Decay**: Remove stale obstacle detections

## Key Methods

### update()
- **Inputs**:
  - `points`: List[LidarPoint] from LiDAR sensor
  - `pose`: Current vessel pose for coordinate transformation
- **Process**:
  1. Transform each point to ENU coordinates
  2. Filter by height to remove wave noise
  3. Accumulate confidence in grid cells
  4. Apply temporal decay to existing cells
  5. Inflate confirmed obstacles
  6. Prune stale cells
- **Output**: Dict[(gx,gy) → CostCell] for unified map

### Coordinate Transformation
- **Body to ENU**: Rotate points by vessel heading, translate by position
- **Mathematical**: 
  ```python
  x_enu = x_body * cos(yaw) - y_body * sin(yaw) + pose.x
  y_enu = x_body * sin(yaw) + y_body * cos(yaw) + pose.y
  ```

## Confidence Model

### Accumulation
- **HIT_INC = 0.30**: Confidence increment per LiDAR detection
- **Temporal Integration**: Requires multiple hits to confirm obstacles
- **Noise Filtering**: Prevents single spurious detections from blocking paths

### Decay and Cleanup
- **DECAY = 0.02**: Confidence reduction per frame for unseen cells
- **STALE_THRESH = 0.05**: Remove cells below this confidence
- **Dynamic Environment**: Allows obstacles to disappear (moving boats)

## Safety Features

### Obstacle Inflation
- **INFLATE_CELLS = 1**: Expand obstacles by 1 grid cell (2m total buffer)
- **Safety Margin**: Prevents vessel from planning paths too close to obstacles
- **Conservative Planning**: Better to avoid than risk collision

### Height Filtering
- **HEIGHT_MIN_M**: Minimum height threshold (configurable)
- **Wave Rejection**: Ignores low-elevation returns likely to be water surface
- **Obstacle Focus**: Only considers elevated objects as true obstacles

## Grid System

### Resolution
- **RESOLUTION = 1.0m**: Matches fusion_map.py for consistent spatial indexing
- **Grid Coordinates**: Integer indices for efficient storage and lookup
- **World Alignment**: ENU coordinate system integration

### Cell Structure
```python
CostCell {
    'gx': grid_x, 'gy': grid_y,
    'obstacle_conf': confidence,    # 0.0-1.0
    'height': avg_height,           # meters
    'inflated': is_inflated,        # boolean
    'last_seen': frame_number       # temporal tracking
}
```

## Integration Points

- **Sensor Layer**: Receives LidarPoint data from simulator or real sensor
- **Localization**: Uses vessel pose for coordinate transformation
- **Unified Map**: Provides obstacle cells for global environment model
- **Navigation**: Supplies is_blocked() information for path planning

## Performance Characteristics

### Computational Load
- **Per-Point Processing**: Transform and grid each LiDAR return
- **Grid Operations**: Sparse updates to obstacle confidence map
- **Real-time**: Processes full point clouds at frame rate

### Memory Management
- **Sparse Storage**: Only stores cells with obstacle evidence
- **Automatic Cleanup**: Removes stale cells to prevent memory growth
- **Scalability**: Handles thousands of points efficiently

## Configuration Parameters

```python
RESOLUTION = 1.0        # Grid cell size in meters
HIT_INC = 0.30          # Confidence per detection
DECAY = 0.02            # Confidence decay per frame
OBSTACLE_THRESH = 0.50  # Confirmation threshold
INFLATE_CELLS = 1       # Safety buffer cells
HEIGHT_MIN_M = 0.5      # Minimum obstacle height
```

## Dependencies

- **datatypes**: LidarPoint, Pose, CostCell structures
- **math**: Trigonometric functions for coordinate rotation
- **typing**: Type hints for collections

## Usage in Pipeline

- **Obstacle Detection**: Converts raw LiDAR to navigation constraints
- **Safety Layer**: Provides conservative obstacle avoidance
- **Dynamic Updates**: Adapts to changing environments
- **Multi-sensor Fusion**: Complements camera-based debris detection

## Error Handling

- **Empty Point Clouds**: Returns empty dictionary
- **Invalid Coordinates**: Filters out-of-bounds points
- **Height Bounds**: Configurable thresholds for different environments
- **Temporal Consistency**: Decay mechanism handles sensor dropouts