# ipm_localizer.py

## Purpose

`ipm_localizer.py` performs Inverse Perspective Mapping (IPM) to project camera detections onto the ground plane. It converts 2D image coordinates to 3D world coordinates, enabling spatial reasoning about detected debris relative to the vessel.

## Core Algorithm

### Camera-to-World Projection
1. **Input**: 2D bounding boxes from YOLO detections
2. **Process**: Ray-plane intersection with water surface (Z=0)
3. **Output**: 3D ENU coordinates and real-world distances

### Coordinate Systems

#### Camera Frame
- **Origin**: Camera optical center
- **X**: Right in image plane
- **Y**: Down in image plane  
- **Z**: Along optical axis (forward)

#### Nadir Frame
- **Origin**: Point directly below camera on water surface
- **X**: Right of vessel
- **Y**: Forward (away from camera)
- **Z**: Up

#### ENU Frame
- **Origin**: Vessel starting position
- **X**: East
- **Y**: North
- **Z**: Up

## Key Components

### CameraModel Class
- **Purpose**: Encapsulates camera intrinsic and extrinsic parameters
- **Parameters**:
  - Height above water (CAM_HEIGHT_M)
  - Downward tilt angle (CAM_TILT_DEG)
  - Horizontal field of view (CAM_HFOV_DEG)

### IPMDebrisLocalizer Class
- **Purpose**: Main localization interface
- **Methods**:
  - `localize()`: Converts bounding boxes to world positions
  - `distance_m()`: Calculates real-world distance to detection

## Localization Process

### Single Detection Localization
1. **Extract Contact Point**: Use bottom-center of bounding box (water contact)
2. **Pixel to Ray**: Convert pixel coordinates to 3D ray in camera frame
3. **Ray-Plane Intersection**: Find intersection with Z=0 water plane
4. **Coordinate Transformation**: 
   - Rotate by vessel heading
   - Translate to ENU origin
5. **Distance Calculation**: Euclidean distance from vessel to debris

### Batch Processing
- **Input**: List[BoundingBox] from YOLO
- **Output**: List[DebrisPosition] with ENU coordinates and metadata
- **Filtering**: Removes detections outside valid range

## Camera Parameters

```python
CAM_HEIGHT_M = 2.5    # Camera height above water (meters)
CAM_TILT_DEG = 25.0   # Downward tilt from horizontal (degrees)  
CAM_HFOV_DEG = 70.0   # Horizontal field of view (degrees)
```

### Parameter Effects
- **Height**: Affects maximum detection range and accuracy
- **Tilt**: Determines forward vs downward viewing bias
- **FOV**: Controls angular coverage and pixel resolution

## Mathematical Foundation

### Perspective Projection
- **Pinhole Model**: Linear projection from 3D world to 2D image
- **Intrinsic Parameters**: Focal length, principal point
- **Extrinsic Parameters**: Rotation and translation relative to world

### Ray-Plane Intersection
- **Ray Equation**: Parametric line from camera through pixel
- **Plane Equation**: Z = 0 (water surface)
- **Solution**: Find intersection point using linear algebra

## Integration Points

- **YOLO Layer**: Receives bounding boxes for localization
- **Fusion Map**: Provides debris positions for map building
- **Navigator**: Uses distances for mission planning

## Accuracy Considerations

### Sources of Error
- **Camera Calibration**: Intrinsic parameter accuracy
- **Pose Estimation**: Vessel position and heading errors
- **Water Surface**: Assumes flat water surface
- **Object Height**: Assumes debris contacts water surface

### Range Limitations
- **Maximum Distance**: Limited by camera height and tilt
- **Angular Coverage**: Constrained by field of view
- **Resolution**: Decreases with distance

## Output Format

### DebrisPosition Structure
```python
{
    'x': east_coordinate,      # ENU meters
    'y': north_coordinate,     # ENU meters  
    'distance': range_to_vessel, # meters
    'confidence': detection_confidence,
    'label': object_class
}
```

## Dependencies

- **numpy**: Matrix operations for transformations
- **math**: Trigonometric functions
- **datatypes**: BoundingBox, DebrisPosition structures

## Usage in Pipeline

- **Real-time Processing**: Called each frame with new detections
- **Spatial Reasoning**: Enables distance-based mission decisions
- **Map Building**: Provides ground truth positions for fusion

## Configuration

Camera parameters should be calibrated for specific vessel installation:
- Measure actual camera height and tilt angles
- Calibrate intrinsic parameters if possible
- Adjust for different mounting configurations