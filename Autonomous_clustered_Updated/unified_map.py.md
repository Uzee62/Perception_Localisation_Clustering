# unified_map.py

## Purpose

`unified_map.py` serves as the central spatial database for the autonomous vessel system. It merges debris detection data from the fusion map with obstacle data from the costmap builder, providing a unified representation of the environment for navigation and mission planning.

## Core Functionality

### Multi-Sensor Fusion
- **Debris Layer**: Confirmed debris cells from fusion system
- **Obstacle Layer**: LiDAR-detected obstacles from costmap
- **Cell Classification**: Combines layers into unified cell types

### Spatial Indexing
- **Grid System**: 1.0m resolution coordinate system
- **ENU Coordinates**: East-North-Up world frame
- **Efficient Lookup**: Dictionary-based cell storage

## Key Methods

### update()
- **Inputs**:
  - `debris_cells`: List[DebrisCell] from fusion map
  - `debris_enu_fn`: Coordinate conversion function
  - `cost_cells`: Dict of CostCell from costmap builder
  - `pose`: Current vessel position
- **Process**:
  1. Convert debris positions to grid coordinates
  2. Merge obstacle data from costmap
  3. Classify each cell type
  4. Update cell database

### debris_cells()
- **Output**: List[WorldCell] containing confirmed, uncollected debris
- **Usage**: Provides targets for clustering and collection

### obstacle_cells()
- **Output**: List[WorldCell] with obstacles or debris+obstacle cells
- **Usage**: Navigation obstacle avoidance

### is_blocked()
- **Input**: Grid coordinates (gx, gy)
- **Output**: Boolean indicating if cell blocks navigation
- **Logic**: True for obstacles, inflated areas, or debris+obstacle

## Cell Classification System

### Cell Types
- **"DEBRIS"**: Confirmed debris, collectible
- **"OBSTACLE"**: LiDAR obstacle, avoid
- **"DEBRIS+OBSTACLE"**: Both debris and obstacle present
- **"FREE"**: Navigable space

### Classification Logic
```python
has_debris = debris_confirmed and not collected
has_obstacle = obstacle_conf >= THRESH or inflated
if has_debris and has_obstacle: "DEBRIS+OBSTACLE"
elif has_debris: "DEBRIS"  
elif has_obstacle: "OBSTACLE"
else: "FREE"
```

## Coordinate Systems

### Grid to ENU Conversion
- **Resolution**: 1.0m per grid unit
- **Center Offset**: Cell centers at +0.5m from grid origin
- **World Frame**: ENU coordinates for navigation

### Distance Calculations
- **vessel_distance()**: Euclidean distance from vessel to cell
- **Path Planning**: Used for waypoint generation and prioritization

## Data Structures

### WorldCell Fields
- **Grid Coordinates**: gx, gy (integer indices)
- **Cell Type**: Classification string
- **Debris Data**: confidence, confirmed, collected status
- **Obstacle Data**: confidence, height, inflated status
- **Temporal Data**: last_seen timestamps

## Integration Points

- **Fusion Map**: Provides debris cell updates
- **Costmap Builder**: Provides obstacle cell updates
- **Clustering System**: Consumes debris_cells() for zone formation
- **Navigation**: Uses is_blocked() for path planning
- **HUD Display**: Provides data for map visualization

## Performance Characteristics

### Memory Efficiency
- **Sparse Storage**: Only stores occupied cells
- **Dynamic Updates**: Cells added/updated each frame
- **Cleanup**: No explicit cleanup (handled by source systems)

### Real-time Operation
- **Frame Rate**: Updates each processing frame
- **Query Speed**: O(1) dictionary lookups
- **Scalability**: Handles hundreds of cells efficiently

## Configuration

### Resolution Setting
```python
RESOLUTION = 1.0  # meters per grid cell
```
- Affects spatial precision vs memory usage
- Must match fusion_map.py resolution

### Obstacle Threshold
```python
OBSTACLE_THRESH = 0.50  # Confidence threshold
```
- Determines when LiDAR detections become obstacles
- Balances sensitivity vs false positives

## Dependencies

- **datatypes**: WorldCell, DebrisCell, CostCell, Pose
- **typing**: Type hints for collections
- **math**: Distance and coordinate calculations

## Usage Patterns

### Update Cycle
```python
# Each frame
unified.update(debris_cells, coord_fn, cost_cells, vessel_pose)

# Query for planning
debris = unified.debris_cells()
obstacles = unified.obstacle_cells()

# Navigation checks
if unified.is_blocked(gx, gy):
    # Avoid this cell
```

### Spatial Queries
- **Range Queries**: Get cells within distance/bounding box
- **Type Filtering**: Extract specific cell types
- **Coordinate Conversion**: Grid ↔ ENU transformations

## Error Handling

- **Missing Cells**: Returns None/default values for empty areas
- **Coordinate Bounds**: No explicit bounds checking
- **Data Consistency**: Assumes valid inputs from fusion/costmap systems