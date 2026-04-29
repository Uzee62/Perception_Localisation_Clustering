# ekf_localizer.py

## Purpose

`ekf_localizer.py` implements an Extended Kalman Filter (EKF) that fuses noisy GPS position fixes with high-frequency IMU orientation data to provide smooth, accurate vessel pose estimates for navigation and control.

## Kalman Filter Architecture

### State Vector
```
[x, y, yaw]  # East position, North position, heading angle
```

### Process Model
- **Motion**: Constant speed motion model
- **Heading**: Direct IMU yaw integration
- **Noise**: Process noise on position and heading

### Measurement Model
- **GPS**: Position measurements (lat/lon converted to ENU)
- **Update Rate**: ~5 Hz GPS fixes
- **Noise**: GPS position uncertainty (2.5m standard deviation)

## Key Methods

### predict()
- **Input**: IMU reading, time step, current speed
- **Process**:
  1. Dead reckoning using current speed and heading
  2. Update heading from IMU yaw measurement
  3. Propagate state covariance with process noise
- **Frequency**: Called every frame (30 Hz)

### update()
- **Input**: GPS fix when available
- **Process**:
  1. Convert GPS lat/lon to ENU coordinates
  2. Compute measurement innovation (difference)
  3. Calculate Kalman gain
  4. Update state estimate and covariance
- **Frequency**: Called when GPS fix arrives (~5 Hz)

### get_pose()
- **Output**: Current Pose estimate (x, y, yaw)
- **Usage**: Provides smoothed pose for navigation and mapping

## Coordinate Transformations

### GPS to ENU Conversion
- **Latitude**: `(lat - ORIGIN_LAT) / DEG_PER_METRE`
- **Longitude**: `(lon - ORIGIN_LON) / (DEG_PER_METRE * cos(lat))`
- **Origin**: Configurable reference point (default: Kashmir region)

### Units
- **Position**: Meters (ENU coordinates)
- **Heading**: Degrees (0° = North, clockwise positive)
- **Time**: Seconds (dt parameter)

## Filter Tuning

### Process Noise (Q)
```python
Q = np.diag([0.05, 0.05, 0.01])  # [x_noise, y_noise, yaw_noise]
```
- Position noise: 0.05 m² (moderate trust in motion model)
- Heading noise: 0.01 deg² (high trust in IMU)

### Measurement Noise (R)
```python
R_gps = np.diag([2.5, 2.5])  # GPS position uncertainty
```
- GPS noise: 2.5m standard deviation each axis
- Matches typical GPS accuracy under good conditions

### Initial Covariance (P)
```python
P = np.eye(3) * 2.0  # Initial uncertainty
```
- 2.0 unit initial uncertainty on all states

## Integration Points

- **Sensor Simulator**: Provides GPS/IMU data for testing
- **Pipeline Runner**: Called each frame for pose updates
- **Navigation System**: Uses pose for waypoint tracking
- **Mapping System**: Provides reference frame for all spatial data

## Performance Characteristics

### Accuracy
- **Position**: Sub-meter accuracy with good GPS
- **Heading**: IMU-grade accuracy between GPS updates
- **Smoothness**: Eliminates GPS jitter and outliers

### Computational Load
- **Lightweight**: Simple 3-state EKF
- **Real-time**: Sub-millisecond execution per frame
- **Memory**: Minimal state storage

## Error Handling

### GPS Outages
- **Dead Reckoning**: Continues with IMU-only updates
- **Covariance Growth**: Uncertainty increases during outages
- **Recovery**: Automatic correction when GPS returns

### Sensor Failures
- **IMU Loss**: Falls back to last known heading
- **GPS Loss**: Continues with dead reckoning
- **Validation**: Checks for reasonable measurement values

## Dependencies

- **numpy**: Matrix operations for Kalman filter math
- **math**: Trigonometric functions for coordinate conversion
- **datatypes**: GPSFix, IMUReading, Pose structures

## Usage Patterns

### Initialization
```python
ekf = EKFLocalizer()
# Initial pose is (0,0,0) at origin
```

### Main Loop
```python
# Every frame
ekf.predict(imu_reading, dt, current_speed)

# When GPS available
if gps_fix:
    ekf.update(gps_fix)

# Get current pose
pose = ekf.get_pose()
```

## Configuration

- **Origin Coordinates**: Set ORIGIN_LAT/LON for local area
- **GPS Noise**: Adjust R_gps based on GPS quality
- **Process Noise**: Tune Q based on vessel dynamics
- **Update Rates**: Designed for 30 Hz IMU, 5 Hz GPS