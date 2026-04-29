# Autonomous Vessel Debris Collection Pipeline

## Overview

This autonomous vessel system implements a progressive clustering-based debris collection pipeline for marine cleanup operations. The system processes real-time sensor data from cameras, lidar, and vessel positioning to detect, cluster, and navigate to debris fields in a maritime environment.

The core innovation is **progressive clustering**: instead of clustering all debris at once, clusters form sequentially as new debris appears, allowing the vessel to start collecting immediately while continuing to detect and plan for additional debris zones.

## Pipeline Architecture

The pipeline consists of multiple layers that process data sequentially:

### Layer 0: Sensors (layer00_sensors.py)
- **Input**: Raw camera frames, lidar data
- **Processing**: Sensor fusion and preprocessing
- **Output**: Processed sensor data for higher layers

### Layer 1: Localization (layer01_ekf.py)
- **Input**: IMU, GPS, odometry data
- **Processing**: Extended Kalman Filter for vessel pose estimation
- **Output**: Accurate vessel position and heading

### Layer 2a: Lidar Processing (layer02a_lidar.py)
- **Input**: Lidar point clouds
- **Processing**: Obstacle detection and mapping
- **Output**: Obstacle grid map

### Layer 2b: IPM Processing (layer02b_ipm.py)
- **Input**: Camera frames
- **Processing**: Inverse Perspective Mapping for ground plane projection
- **Output**: Bird's-eye view of the scene

### Layer 3: Fusion (layer03_fusion.py)
- **Input**: Lidar obstacles, IPM projections, YOLO detections
- **Processing**: Multi-sensor data fusion
- **Output**: Unified debris and obstacle map

### Layer 4: Navigation (layer04_nav.py)
- **Input**: Fused map, vessel pose, mission goals
- **Processing**: Path planning and mission execution
- **Output**: Navigation commands (speed, heading, waypoints)

## Progressive Clustering System

The clustering system in `cluster_mission.py` implements:

1. **First Cluster Formation**: Forms quickly with minimal debris (MIN_CELLS_FIRST = 10)
2. **Progressive Addition**: New clusters form from remaining debris as it appears
3. **No Overlap**: Cells assigned to completed zones are excluded from new clusters
4. **Priority-Based Execution**: Vessel works on nearest cluster first

### DBSCAN Parameters
- **EPS**: 6.0m - merges debris within 6 meters
- **MIN_SAMPLES**: 10 - minimum cells to form a cluster
- **MIN_CELLS_FIRST**: 10 - threshold for first cluster
- **MIN_CELLS_NEW**: 8 - threshold for subsequent clusters

## Inputs

### Primary Inputs
- **Video Feed**: RGB camera stream for object detection and IPM
- **Lidar Data**: Point cloud data for obstacle detection
- **Vessel Sensors**: IMU, GPS, compass for localization
- **Configuration**: YAML/JSON files with camera calibration, vessel parameters

### Data Flow
```
Camera Frames → YOLO Detection → IPM Projection
Lidar Points → Obstacle Filtering → Grid Mapping
Sensor Fusion → Unified Map → Clustering → Mission Planning
```

## Outputs

### Real-time Outputs
- **Navigation Commands**: Speed, heading, waypoint targets
- **Video Overlay**: Annotated frames with detections, zones, vessel status
- **HUD Display**: Real-time status including:
  - Vessel pose (position, heading)
  - Detection counts (YOLO, debris cells, obstacles)
  - Zone status (active/total zones, current target)
  - Mission commands (COLLECT, TRANSIT, SWEEP, etc.)

### Persistent Outputs
- **JSON Export** (`zones_output.json`): Complete zone data including:
  - Cluster ID, status, centroid coordinates
  - Bounding box (min/max x,y)
  - Member count, waypoints, current waypoint index
  - Distance from vessel, priority score
- **Video Recording**: Processed video with HUD overlay

## Key Components

### Core Files
- `pipeline_runner.py`: Main orchestration and video processing
- `cluster_mission.py`: Progressive clustering and zone management
- `navigator.py`: Mission state machine and path execution
- `unified_map.py`: Centralized map representation

### Supporting Files
- `datatypes.py`: Data structures (DebrisCluster, WorldCell, etc.)
- `sensor_sim.py`: Simulated sensor data for testing
- `yolo_layer.py`: YOLOv8 object detection integration
- `ipm_localizer.py`: Camera-to-ground coordinate transformation
- `ekf_localizer.py`: Pose estimation and tracking
- `fusion_map.py`: Multi-sensor data integration
- `costmap_builder.py`: Navigation cost map generation

## Mission States

The vessel operates through these states:
- **IDLE**: Waiting for sufficient debris
- **TRANSIT**: Moving to zone centroid
- **SWEEPING**: Following lawnmower pattern within zone
- **ZONE_SWEEP**: Sweeping specific zone waypoints
- **COLLECT**: Executing collection maneuvers
- **AVOID**: Obstacle avoidance behavior
- **MISSION_COMPLETE**: All zones cleared

## Zone Lifecycle

Each debris cluster progresses through:
- **PENDING**: Cluster formed but not yet targeted
- **TRANSIT**: Vessel moving toward cluster
- **SWEEPING**: Active collection within cluster bounds
- **DONE**: Collection complete, zone frozen

## Usage

1. **Setup**: Configure camera calibration and vessel parameters
2. **Launch**: Run `main.py` or `pipeline_runner.py`
3. **Monitor**: View HUD overlay and JSON exports
4. **Analysis**: Review `zones_output.json` for mission data

## Running the Pipeline

### Prerequisites

Before running the pipeline, ensure you have the required dependencies installed:

```bash
# Install Python dependencies
pip install opencv-python numpy torch ultralytics

# For GPU acceleration (optional)
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu118

# Verify YOLO model exists
ls best.pt  # Should be in the project root
```

### Configuration

1. **Camera Calibration**: Adjust camera parameters in `ipm_localizer.py`:
   ```python
   CAM_HEIGHT_M = 2.5    # Camera height above water (meters)
   CAM_TILT_DEG = 25.0   # Downward tilt angle (degrees)
   CAM_HFOV_DEG = 70.0   # Horizontal field of view (degrees)
   ```

2. **Clustering Parameters**: Tune clustering in `cluster_mission.py`:
   ```python
   EPS = 6.0              # DBSCAN merge distance (meters)
   MIN_SAMPLES = 10       # Minimum cells per cluster
   MIN_CELLS_FIRST = 10   # First cluster threshold
   MIN_CELLS_NEW = 8      # Subsequent cluster threshold
   ```

3. **Sensor Simulation**: Configure simulated environment in `sensor_sim.py`:
   ```python
   OBSTACLE_ARC_DEG = 40  # Simulated obstacle arc width
   LIDAR_MAX_RANGE = 30.0 # LiDAR detection range
   ```

### Execution

#### Method 1: Direct Python Execution
```bash
# Navigate to the project directory
cd /path/to/Autonomous_clustered_Updated

# Run the main pipeline
python pipeline_runner.py
```

#### Method 2: With Video Input
```bash
# Run with a specific video file
python pipeline_runner.py --input video.mp4

# Run with camera device
python pipeline_runner.py --input 0  # Use default camera
```

#### Method 3: Development Mode (with sensor simulation)
```bash
# Run with simulated sensors (default mode)
python pipeline_runner.py
```

### Command Line Options

The pipeline supports several command-line arguments:

```bash
python pipeline_runner.py [options]

py pipeline_runner.py --video ..\vid08.mp4 --model ..\best.pt --show --out result.mp4

Options:
  --input PATH        Video file path or camera device ID (default: simulation)
  --output PATH       Output video file path (optional)
  --config PATH       Configuration file path (optional)
  --verbose           Enable detailed logging
  --no-display        Run without GUI window
```

### Monitoring Execution

#### Real-time Monitoring
- **HUD Display**: Shows vessel status, detections, and zone information
- **Console Output**: Displays clustering progress and navigation commands
- **Video Overlay**: Annotated frames with bounding boxes and zone boundaries

#### Key HUD Elements
- **Frame Counter**: Current processing frame
- **Vessel Pose**: Position (x,y) and heading in meters/degrees
- **Detection Stats**: YOLO detections, confirmed debris cells, obstacles
- **Zone Status**: Active zones with status (PENDING/TRANSIT/SWEEPING/DONE)
- **Navigation**: Current command (COLLECT/TRANSIT/SWEEP/ZONE_SWEEP)

#### Output Files
- **`zones_output.json`**: Complete mission data and zone information
- **Annotated video**: Processed video with HUD overlay (if output specified)



## Dependencies

- OpenCV (cv2)
- NumPy
- PyTorch (for YOLO)
- JSON/YAML for configuration

## Performance Characteristics

- **Real-time Processing**: 30 FPS video processing
- **Clustering**: DBSCAN with spatial indexing
- **Navigation**: A* pathfinding on cost maps
- **Memory**: Efficient cell-based mapping system


### Replacing Simulated Sensors with Real Hardware
The simulator in sensor_sim.py is the only file that needs replacing when deploying on the real vessel. The rest of the pipeline is hardware-agnostic.

# Simulated                          Replace with

sensor_sim.gps()                   Serial NMEA GPS driver
sensor_sim.imu()                   serial IMU 
driversensor_sim.lidar()           LiDAR SDK driver