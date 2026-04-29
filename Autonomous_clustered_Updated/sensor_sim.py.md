# sensor_sim.py

## Purpose

`sensor_sim.py` provides simulated sensor data for development and testing of the autonomous vessel pipeline. It generates realistic GPS, IMU, and LiDAR readings based on ground-truth vessel pose, allowing the system to be tested without physical hardware.

## Simulated Sensors

### GPS Simulation
- **Purpose**: Provides noisy position fixes for localization
- **Characteristics**:
  - 5 Hz update rate (every ~4 frames at 30 FPS)
  - Configurable noise (default 1.5m standard deviation)
  - HDOP values between 0.8-2.0
  - Lat/lon conversion from ENU coordinates

### IMU Simulation
- **Purpose**: Generates inertial measurement data
- **Outputs**:
  - Yaw angle with 0.5° noise
  - Pitch/roll with 0.3°/1.0° noise respectively
  - X/Y accelerations with 0.05 m/s² noise
- **Realism**: Per-frame updates for continuous motion sensing

### LiDAR Simulation
- **Purpose**: Creates 360° point cloud for obstacle detection
- **Characteristics**:
  - 360 rays (1° resolution)
  - 30m maximum range
  - 0.05m noise standard deviation
  - Simulated obstacle arcs for testing

## Key Methods

### update_truth()
- **Input**: Current vessel pose (ground truth)
- **Purpose**: Updates simulator with true vessel state
- **Usage**: Called each frame before sensor readings

### gps()
- **Output**: GPSFix with noisy lat/lon coordinates
- **Timing**: Returns valid fix every ~4 frames, None otherwise
- **Noise Model**: Gaussian noise added to true position

### imu()
- **Output**: IMUReading with noisy orientation and acceleration
- **Timing**: Returns reading every frame
- **Noise Model**: Independent Gaussian noise on each axis

### lidar()
- **Output**: List[LidarPoint] representing 360° scan
- **Process**:
  1. Casts rays in all directions from vessel position
  2. Detects simulated obstacles within range
  3. Adds measurement noise
  4. Returns polar coordinates (r, theta, z)

## Simulated Environment

### Obstacle Generation
- **Ring Pattern**: Obstacles placed at fixed radius (8.0m)
- **Arc Coverage**: Configurable angular width (default 40°)
- **Bearing Offset**: Adjustable obstacle position relative to vessel

### Coordinate Systems
- **ENU Input**: East-North-Up coordinates from EKF/localization
- **GPS Output**: WGS84 latitude/longitude with realistic noise
- **LiDAR Output**: Polar coordinates relative to vessel

## Integration Points

- **EKF Localizer**: Provides ground-truth pose for simulation
- **Pipeline Runner**: Called each frame for sensor data
- **Fusion System**: Simulated data fed into multi-sensor fusion

## Configuration Parameters

```python
# GPS settings
GPS_NOISE_M = 1.5      # Position noise in meters
GPS_HDOP_MIN = 0.8     # Minimum HDOP value
GPS_HDOP_MAX = 2.0     # Maximum HDOP value

# IMU settings  
IMU_YAW_STD = 0.5      # Yaw noise in degrees
IMU_PITCH_STD = 0.3    # Pitch noise in degrees
IMU_ROLL_STD = 1.0     # Roll noise in degrees
IMU_ACC_STD = 0.05     # Acceleration noise in m/s²

# LiDAR settings
LIDAR_RAYS = 360       # Number of scan rays
LIDAR_MAX_RANGE = 30.0 # Maximum detection range
LIDAR_NOISE = 0.05     # Range noise standard deviation
```

## Usage in Development

### Testing Pipeline
- **Offline Development**: Test algorithms without hardware
- **Controlled Scenarios**: Known obstacle positions and vessel motion
- **Performance Benchmarking**: Consistent test conditions

### Production Transition
- **Drop-in Replacement**: Same interface as real sensors
- **ROS Integration**: Can be replaced with ROS sensor drivers
- **Hardware Abstraction**: Minimal code changes required

## Realism Features

- **Temporal Characteristics**: GPS update rates, IMU frequencies
- **Noise Models**: Realistic sensor noise distributions
- **Environmental Effects**: Range limitations, angular resolution
- **Geometric Accuracy**: Proper coordinate transformations

## Dependencies

- **math**: Trigonometric functions for coordinate conversion
- **random**: Gaussian noise generation
- **datatypes**: GPSFix, IMUReading, LidarPoint structures

## Output Formats

- **GPS**: WGS84 coordinates with HDOP quality metric
- **IMU**: Euler angles and linear accelerations
- **LiDAR**: Polar coordinate points (range, bearing, height)