# fusion_map.py

## Purpose

`fusion_map.py` implements temporal fusion of debris detections to build a confidence map. It accumulates evidence over multiple frames to distinguish persistent debris from transient detections or noise, providing reliable debris locations for mission planning.

## Core Algorithm

### Confidence Accumulation
- **Multi-frame Integration**: Requires 3+ consecutive detections to confirm debris
- **Temporal Filtering**: Builds confidence gradually rather than instant confirmation
- **Decay Mechanism**: Slowly reduces confidence for unseen debris

### Spatial Resolution
- **Grid Size**: 1.0m × 1.0m cells
- **Coverage**: Supports debris fields up to 12m × 10m (120 cells)
- **Separation**: Fine enough to distinguish individual debris groups

## Key Methods

### update()
- **Input**: List[DebrisPosition] from IPM localizer
- **Process**:
  1. Convert ENU coordinates to grid cells
  2. Accumulate confidence for each detection
  3. Apply bonuses for close/large detections
  4. Decay confidence for unhit cells
  5. Confirm cells meeting threshold
- **Output**: Updates internal confidence map

### confirmed_cells()
- **Output**: List[DebrisCell] with confidence >= CONFIRM_THRESH
- **Usage**: Provides reliable debris locations for clustering

### newly_confirmed()
- **Output**: List[DebrisCell] confirmed in current frame
- **Usage**: Tracks new debris discoveries

## Confidence Model

### Accumulation Rules
```python
base_confidence = HIT_INC * detection_confidence
bonus = min(BONUS_MAX, distance_bonus + size_bonus)
total = min(1.0, base_confidence + bonus)
```

### Confirmation Threshold
- **CONFIRM_THRESH = 0.60**: Requires strong accumulated evidence
- **Consecutive Hits**: Needs multiple detections to reach threshold
- **Anti-noise**: Prevents false positives from single-frame detections

### Decay Mechanism
- **DECAY = 0.008**: Slow reduction in confidence per frame
- **Stale Removal**: Cells below STALE_THRESH are cleaned up
- **Persistence**: Confirmed debris remains detectable for extended periods

## Spatial Processing

### Grid Conversion
- **Resolution**: 1.0m cells for fine-grained mapping
- **Coordinate System**: ENU meters to integer grid coordinates
- **Boundary Handling**: Proper rounding and indexing

### Detection Filtering
- **Bounding Box Limits**: Ignores detections larger than MAX_BBOX_AREA
- **Collected Cells**: Skips cells marked as collected
- **Duplicate Handling**: Accumulates multiple detections per cell

## Bonuses and Enhancements

### Distance Bonus
- **Close Detections**: Higher confidence for nearby debris
- **Rationale**: Closer objects are more reliably detected

### Size Bonus
- **Large Objects**: Bonus for bigger bounding boxes
- **Rationale**: Larger objects provide stronger evidence

### Confidence Scaling
- **YOLO Integration**: Uses detection confidence as base value
- **Accumulation**: Builds evidence over time
- **Saturation**: Caps at 1.0 maximum confidence

## Integration Points

- **IPM Localizer**: Receives DebrisPosition detections
- **Unified Map**: Contributes debris cells to global map
- **Clustering System**: Provides confirmed cells for zone formation
- **Navigation**: Uses confirmed debris for mission planning

## Performance Characteristics

### Memory Management
- **Sparse Storage**: Only stores cells with detections
- **Cleanup**: Removes stale low-confidence cells
- **Scalability**: Handles hundreds of cells efficiently

### Real-time Operation
- **Frame Rate**: Processes detections each frame (30 Hz)
- **Computational Load**: Lightweight per-cell operations
- **Temporal Smoothing**: Reduces noise while maintaining responsiveness

## Tuning Parameters

```python
RESOLUTION = 1.0        # Grid cell size in meters
CONFIRM_THRESH = 0.60   # Confidence threshold for confirmation
HIT_INC = 0.25          # Confidence increment per detection
BONUS_MAX = 0.05        # Maximum bonus confidence
DECAY = 0.008           # Confidence decay per frame
STALE_THRESH = 0.02     # Threshold for cell removal
```

## Output Formats

### DebrisCell Structure
```python
{
    'gx': grid_x,           # Grid coordinate
    'gy': grid_y,           # Grid coordinate  
    'confidence': conf,     # Accumulated confidence 0.0-1.0
    'confirmed': bool,      # Whether meets confirmation threshold
    'collected': bool,      # Whether collected by vessel
    'last_seen': frame_no,  # Last detection frame
    'avg_bbox_area': area   # Average bounding box size
}
```

## Dependencies

- **datatypes**: DebrisPosition, DebrisCell structures
- **typing**: Type hints for collections
- **math**: Grid coordinate calculations

## Usage in Pipeline

- **Temporal Fusion**: Converts noisy detections to reliable map
- **Mission Planning**: Provides confirmed debris for clustering
- **Progress Tracking**: Maintains collection status per cell
- **Visualization**: Supports map display in HUD