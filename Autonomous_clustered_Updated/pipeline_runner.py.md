# pipeline_runner.py

## Purpose

`pipeline_runner.py` is the main orchestration engine for the autonomous vessel pipeline. It coordinates all processing layers, manages the video processing loop, and provides real-time visualization through the Heads-Up Display (HUD) overlay.

## Core Functionality

### Main Processing Loop
- **Video Capture**: Reads frames from camera or video file
- **Sensor Simulation**: Generates synthetic sensor data for testing
- **Multi-layer Processing**: Executes sensor → localization → fusion → navigation pipeline
- **Real-time Display**: Renders HUD overlay with status information
- **Output Recording**: Saves processed video with annotations

### Pipeline Stages

1. **Sensor Input**: Camera frames, IMU, GPS simulation
2. **Localization**: EKF pose estimation from sensor data
3. **Detection**: YOLO object detection on video frames
4. **IPM Processing**: Ground plane projection for spatial reasoning
5. **Fusion**: Multi-sensor data integration into unified map
6. **Clustering**: Progressive debris zone formation
7. **Navigation**: Mission planning and command generation
8. **Visualization**: HUD rendering and zone display

## Key Methods

### main()
- **Purpose**: Entry point for the pipeline execution
- **Setup**: Initializes all layer objects and video I/O
- **Loop**: Processes frames until completion or interruption
- **Cleanup**: Saves final outputs and closes resources

### draw_hud()
- **Purpose**: Renders comprehensive status overlay on video frames
- **Sections**:
  - **Header**: Pipeline title and frame information
  - **Pose Data**: Vessel position (x,y) and heading
  - **Detection Stats**: YOLO detections, debris cells, obstacles
  - **Zone Status**: Active/total zones with status indicators
  - **Mission Commands**: Current navigation command and targets
  - **Mini-map**: Bird's-eye view of vessel and zones

### Zone Visualization
- **Color Coding**: Different colors for each zone status
- **Bounding Boxes**: Rectangular overlays showing zone boundaries
- **Waypoints**: Dots showing lawnmower collection paths
- **Status Labels**: Short status indicators (P, T, S, D)

## HUD Display Elements

### Status Colors
```python
STATUS_COLORS = {
    "PENDING":  (0,   200, 255),  # Yellow
    "TRANSIT":  (255, 200, 0  ),  # Cyan  
    "SWEEPING": (0,   255, 80 ),  # Green
    "DONE":     (70,  70,  70 ),  # Grey
}
```

### Information Display
- **Frame Number**: Current processing frame
- **Vessel Pose**: ENU coordinates and heading
- **Detection Counts**: YOLO boxes, confirmed debris, obstacles
- **Collection Progress**: Number of collected items
- **Zone Information**: ID, status, centroid, distance, waypoint progress
- **Navigation Commands**: Current action (COLLECT, TRANSIT, SWEEP, etc.)

## Coordinate Systems

### ENU to Pixel Conversion
- **enu_to_pixel()**: Transforms East-North-Up coordinates to camera pixels
- **Purpose**: Projects 3D world positions onto 2D video frames
- **Process**: 
  1. Translate relative to vessel position
  2. Rotate by vessel heading
  3. Apply camera intrinsic parameters
  4. Perspective projection to image coordinates

### Mini-map Rendering
- **Fixed Scale**: 30m × 20m view centered on vessel
- **Cell Visualization**: Green dots for debris, red for obstacles
- **Zone Overlays**: Colored rectangles for active zones
- **Vessel Indicator**: Central reference point

## Integration Points

- **SensorSimulator**: Provides synthetic data for development/testing
- **EKFLocalizer**: Updates vessel pose each frame
- **YOLODetectionLayer**: Detects objects in video frames
- **IPMDebrisLocalizer**: Projects detections to ground plane
- **DebrisFusionMap**: Combines multiple sensor inputs
- **UnifiedMap**: Maintains global debris/obstacle state
- **Navigator**: Generates movement commands
- **ClusterMissionPlanner**: Manages debris zone formation

## Performance Monitoring

- **Frame Rate**: Targets 30 FPS processing
- **Timing**: Tracks processing time per frame
- **Debug Output**: Console logging of pipeline state
- **Visualization**: Real-time feedback through video overlay

## Configuration Options

- **Video Input**: File path or camera device
- **Output Recording**: Optional video file saving
- **Display Mode**: Windowed or headless operation
- **Debug Flags**: Enable/disable various logging levels

## Output Files

- **Processed Video**: Annotated video with HUD overlay
- **Zones JSON**: Exported from clustering system
- **Console Logs**: Processing statistics and debug information