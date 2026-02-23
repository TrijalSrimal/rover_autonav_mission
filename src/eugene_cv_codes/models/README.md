Place trained detector weights here.

Expected default file:
- best.pt

Supported classes for SAR mission mapping:
- MALLET
- BOTTLE (or WATER_BOTTLE)

You can override model path at launch/runtime:
- ros2 launch eugene_cv_codes camera_perception.launch.py params_file:=...
- set `model_path` in params YAML
