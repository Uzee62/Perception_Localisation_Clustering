# yolo_layer.py

## Purpose

`yolo_layer.py` implements the YOLOv8 object detection layer that identifies debris objects in camera frames. It serves as the primary detection mechanism for the autonomous vessel's perception system.

## Core Functionality

### YOLOv8 Integration
- **Model Loading**: Loads pre-trained YOLOv8 model from file path
- **GPU/CPU Support**: Configurable device selection for inference
- **Confidence Thresholding**: Filters detections below confidence threshold

### Detection Process
1. **Input**: BGR image frame from camera
2. **Inference**: Runs YOLOv8 model on frame
3. **Post-processing**: Converts raw detections to BoundingBox objects
4. **Output**: List of detections and annotated visualization frame

## Key Methods

### __init__()
- **Parameters**:
  - `model_path`: Path to YOLOv8 model file (.pt)
  - `conf_threshold`: Minimum confidence for valid detections (default 0.35)
  - `device`: "cpu" or "cuda" for inference device
- **Initialization**: Loads model and sets up inference parameters

### detect()
- **Input**: OpenCV BGR image frame (numpy array)
- **Process**:
  1. Runs YOLO inference with specified confidence threshold
  2. Extracts bounding box coordinates from results
  3. Converts to BoundingBox dataclass format
  4. Generates annotated visualization frame
- **Output**: Tuple of (bounding_boxes, annotated_frame)

## BoundingBox Format

Each detection includes:
- **cx, cy**: Center coordinates (pixels)
- **w, h**: Width and height (pixels)
- **conf**: Confidence score (0.0-1.0)
- **label**: Class name string (e.g., "debris", "boat")

## Integration Points

- **Pipeline Runner**: Called each frame for object detection
- **IPM Localizer**: Bounding boxes used for ground plane projection
- **Fusion Map**: Detections combined with other sensor data

## Performance Considerations

- **Real-time Processing**: Optimized for 30 FPS operation
- **Memory Management**: Efficient tensor operations
- **Device Selection**: Automatic GPU detection when available

## Configuration

### Model Path
- Default: `C:\Users\LENOVO\Desktop\autonomous\best.pt`
- Should be updated for different trained models

### Confidence Threshold
- Default: 0.35
- Higher values reduce false positives but may miss detections
- Lower values increase sensitivity but add noise

### Device Selection
- **CPU**: Slower but universally available
- **CUDA**: GPU acceleration for better performance

## Dependencies

- **ultralytics**: YOLOv8 Python package
- **torch**: PyTorch deep learning framework
- **numpy**: Array operations
- **opencv**: Image processing (for annotated frames)

## Output Format

Returns tuple containing:
1. **List[BoundingBox]**: Structured detection data
2. **np.ndarray**: Annotated image with bounding boxes drawn

## Error Handling

- **Model Loading**: Exits with error if ultralytics not installed
- **File Not Found**: Handles missing model files gracefully
- **Device Issues**: Falls back to CPU if GPU unavailable