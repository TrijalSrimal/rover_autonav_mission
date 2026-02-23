# eugene_cv_codes

Perception utilities integrated from PR #1 and adapted for ROS 2 SAR workflow.

## Nodes / Scripts
- `zed_open`: Live ZED RGB + depth viewer (smoke test)
- `zed_image_capture`: Captures one ZED frame to disk
- `detector_node`: Hybrid ARUCO + YOLO detector publishing `/detection`

## Runtime contract
- Input: `camera_topic` (`sensor_msgs/Image`)
- Output: `/detection` (`std_msgs/String`) values include `ARUCO`, `MALLET`, `BOTTLE`
- Status: `/perception_status` (`std_msgs/String`)

## Quick start
```bash
ros2 launch eugene_cv_codes camera_perception.launch.py
```

## Dependencies
See `requirements.txt` for pinned pip packages.
