# Dual-Stream RGB + Thermal (LWIR) Target Perception

Prototype developed for alpine Search-and-Rescue victim detection using parallel YOLOv8 detectors on optical RGB and infrared LWIR streams.

## Contents
- dual_stream_prototype.m — MATLAB dual-stream inference and tactical dashboard (yolov8ObjectDetector on RGB and LWIR thermal frames, multi-target bounding-box & pixel-center extraction).
- yolov8n.mat — Pretrained YOLOv8n detector weights for RGB stream.
- yolov8n_thermal.mat — Pretrained YOLOv8n detector weights for thermal LWIR stream.
- 	hermal_test.mp4 — Sample LWIR thermal test sequence (7.4 MB).

## Large Video Note (gb_test.mp4)
gb_test.mp4 (153 MB) exceeds GitHub's 100 MB file size limit and is kept locally in C:\VTOL_Project\rgb_test.mp4. Place gb_test.mp4 inside Perception/ before running dual_stream_prototype.m.
