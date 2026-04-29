# cluster_mission.py

## Purpose

`cluster_mission.py` implements the progressive clustering-based mission planner that forms debris collection zones sequentially rather than all at once. This allows the vessel to begin collecting debris immediately while continuing to detect and plan for additional debris fields.

## Core Algorithm

### Progressive Clustering Strategy

1. **First Cluster**: Forms quickly when MIN_CELLS_FIRST debris cells are detected
2. **Sequential Formation**: New clusters form from remaining unassigned debris
3. **No Overlap**: Cells assigned to completed zones are permanently excluded
4. **Priority System**: Nearest clusters get highest priority for execution

### DBSCAN Implementation

- **EPS = 6.0m**: Merges debris within 6-meter radius into clusters
- **MIN_SAMPLES = 10**: Requires 10+ cells to form a valid cluster
- **Spatial Filtering**: Excludes cells already assigned to frozen zones

## Key Methods

### update()
- **Input**: List of debris WorldCells, UnifiedMap reference, vessel position
- **Process**: 
  1. Filter out already-assigned cells
  2. Check minimum cell threshold
  3. Run DBSCAN clustering on available cells
  4. Select best cluster (most cells, closest to vessel)
  5. Create DebrisCluster with lawnmower waypoints
  6. Mark cells as assigned
- **Output**: Boolean indicating if new zone was built

### _build_single_cluster()
- **Purpose**: Creates one cluster from available cells
- **Algorithm**:
  1. Convert WorldCells to ENU coordinates
  2. Run DBSCAN clustering
  3. Calculate cluster centroid and bounding box
  4. Generate lawnmower waypoints within bounds
  5. Return DebrisCluster object

### _filter_assigned_cells()
- **Purpose**: Prevents clustering of cells already in zones
- **Method**: Set-based lookup of (gx, gy) coordinates

### _save_zones_to_json()
- **Purpose**: Exports all zones to JSON for analysis/visualization
- **Format**: Structured data with centroids, bounding boxes, waypoints, status

## Zone Management

### Zone States
- **PENDING**: Cluster formed, waiting for vessel
- **TRANSIT**: Vessel moving toward cluster centroid
- **SWEEPING**: Active collection within zone bounds
- **DONE**: Collection complete, zone frozen

### Zone Properties
- **Bounding Box**: Padded area for waypoint generation
- **Waypoints**: Lawn mower pattern for systematic coverage
- **Priority**: Distance-based scoring for mission planning

## Integration Points

- **UnifiedMap**: Provides coordinate conversion and obstacle checking
- **Navigator**: Receives zone updates for mission execution
- **Pipeline Runner**: Calls update() each frame with new debris data

## Tuning Parameters

```python
MIN_CELLS_FIRST = 10    # First cluster threshold
MIN_CELLS_NEW = 8       # Subsequent cluster threshold  
EPS = 6.0               # DBSCAN merge distance
MIN_SAMPLES = 10        # Minimum cluster size
PADDING = 5.0           # Zone boundary padding
LANE_SPACING = 0.8      # Waypoint spacing
```

## Output Format

The JSON export (`zones_output.json`) contains:
- Cluster metadata (ID, status, centroid)
- Spatial bounds (bounding box)
- Collection path (waypoints array)
- Progress tracking (current waypoint, priority)
- Distance metrics (from vessel)

## Performance Characteristics

- **Incremental Processing**: Processes only new debris each frame
- **Memory Efficient**: Set-based cell tracking prevents duplicates
- **Real-time**: DBSCAN runs in O(n²) but with small n per update
- **Scalable**: Handles multiple zones without recomputing existing ones