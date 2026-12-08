# vision/weights/

Drop a fire/smoke YOLO model here as **`fire_yolov8.pt`** to enable the YOLO backend of
`vision/detector.py`. Or point to any path with the `FIRE_YOLO_WEIGHTS` environment variable.

- Class names must contain `fire` (or `flame`) and `smoke`. Other classes are ignored.
- Requires `pip install ultralytics`. Without it, or without weights, the detector uses its built-in OpenCV fallback.
- Check which backend is active: `python vision/run_demo.py --synthetic --frames 1` prints `"backend": "yolo"` or `"opencv"`.
- Models under ~50 MB (e.g. YOLOv8n/s) can be committed. Share larger ones via a download link.
