#!/usr/bin/env python3
"""Standby YOLOv11s real-time object detector (Laptop & Jetson ready)."""

from __future__ import annotations

import argparse
import os
import threading
import time
from collections import Counter
from typing import Union

import cv2
import numpy as np
import torch
from ultralytics import YOLO

TARGET_CLASSES = frozenset({"person", "dog", "cat", "car", "truck", "motorcycle", "bus"})
CLASS_COLORS = {
    "person": (0, 255, 0),
    "car": (255, 180, 0),
    "motorcycle": (0, 200, 255),
    "bus": (255, 100, 100),
    "truck": (200, 100, 255),
    "dog": (0, 255, 255),
    "cat": (255, 200, 200),
}


class CameraStream:
    """Latest-frame reader: zero buffer lag on live cameras, sequential on video files."""

    def __init__(self, source: Union[int, str]) -> None:
        self.live = isinstance(source, int) or str(source).startswith(("rtsp://", "http://", "/dev/video"))
        self.cap = cv2.VideoCapture(source)
        if not self.cap.isOpened():
            raise RuntimeError(f"Camera/source not accessible: {source}")

        if self.live:
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self.ok, self.frame = self.cap.read()
        self.stopped = not self.ok
        self._lock = threading.Lock()
        self._ready = threading.Event()
        if self.ok:
            self._ready.set()

        if self.live and self.ok:
            threading.Thread(target=self._grab_loop, daemon=True).start()

    def _grab_loop(self) -> None:
        while not self.stopped:
            ok, frame = self.cap.read()
            with self._lock:
                self.ok, self.frame = ok, frame
                if not ok:
                    self.stopped = True
            self._ready.set()

    def read(self) -> tuple[bool, np.ndarray | None]:
        if not self.live:
            return self.cap.read()
        if not self._ready.wait(timeout=2.0):
            return False, None
        self._ready.clear()
        with self._lock:
            return self.ok, self.frame

    def release(self) -> None:
        self.stopped = True
        self._ready.set()
        self.cap.release()


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Standby YOLOv11s Object Detector")
    p.add_argument("--model", default="yolo11s.pt", help="Path to model weights (.pt / .onnx)")
    p.add_argument("--source", default="0", help="Camera index (0), /dev/videoX, RTSP URL, or video path")
    p.add_argument("--imgsz", type=int, default=640, help="Inference input size (default: 640)")
    p.add_argument("--conf", type=float, default=0.45, help="Confidence threshold (default: 0.45)")
    p.add_argument("--iou", type=float, default=0.45, help="NMS IoU threshold (default: 0.45)")
    p.add_argument("--device", default="", help="Override device ('0' for CUDA GPU, 'cpu' for CPU)")
    p.add_argument("--stereo-left", action="store_true", help="Crop left half (raw ZED UVC stereo stream)")
    p.add_argument("--headless", action="store_true", help="Disable GUI window (safe over SSH)")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    source: Union[int, str] = int(args.source) if args.source.isdigit() else args.source
    device = args.device or ("0" if torch.cuda.is_available() else "cpu")
    use_half = device != "cpu" and not args.model.lower().endswith(".onnx")
    headless = args.headless or not os.environ.get("DISPLAY")

    model = YOLO(args.model, task="detect")
    names = model.names
    target_ids = [cid for cid, name in names.items() if name in TARGET_CLASSES] or None

    # Single-frame warmup to avoid initial camera stall
    dummy = np.zeros((args.imgsz, args.imgsz, 3), dtype=np.uint8)
    model.predict(dummy, imgsz=args.imgsz, device=device, half=use_half, verbose=False)

    backend = f"CUDA {'FP16' if use_half else 'FP32'}" if device != "cpu" else "CPU"
    print(f"[READY] Model={args.model} | Device={backend} | Source={source} | Headless={headless}")

    cam = CameraStream(source)
    fps, prev_t, last_log = 0.0, time.perf_counter(), 0.0

    try:
        while True:
            ok, frame = cam.read()
            if not ok or frame is None:
                break

            if args.stereo_left:
                frame = np.ascontiguousarray(frame[:, : frame.shape[1] // 2])
            elif not headless:
                frame = frame.copy()

            t0 = time.perf_counter()
            res = model.predict(
                frame,
                imgsz=args.imgsz,
                conf=args.conf,
                iou=args.iou,
                classes=target_ids,
                device=device,
                half=use_half,
                verbose=False,
            )[0]
            infer_ms = (time.perf_counter() - t0) * 1000.0

            counts: Counter[str] = Counter()
            if res.boxes is not None and len(res.boxes):
                boxes = res.boxes.cpu()
                for (x1, y1, x2, y2), conf, cid in zip(
                    boxes.xyxy.numpy().astype(int),
                    boxes.conf.numpy(),
                    boxes.cls.numpy().astype(int),
                ):
                    label = names[cid]
                    counts[label] += 1
                    if not headless:
                        color = CLASS_COLORS.get(label, (0, 255, 0))
                        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                        cv2.putText(
                            frame,
                            f"{label} {conf:.2f}",
                            (x1, max(y1 - 8, 52)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.55,
                            color,
                            2,
                            cv2.LINE_AA,
                        )

            now = time.perf_counter()
            inst_fps = 1.0 / max(now - prev_t, 1e-6)
            prev_t = now
            fps = inst_fps if fps == 0.0 else (0.9 * fps + 0.1 * inst_fps)

            summary = ", ".join(f"{n} {k.upper()}" for k, n in sorted(counts.items())) or "None"
            hud = f"{fps:4.1f} FPS | {infer_ms:4.1f} ms | {backend} | {summary}"

            if headless:
                if now - last_log >= 1.0:
                    print(hud, flush=True)
                    last_log = now
            else:
                cv2.rectangle(frame, (0, 0), (frame.shape[1], 38), (15, 15, 15), -1)
                cv2.putText(frame, hud, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
                cv2.imshow("YOLOv11s Patrol Detector", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cam.release()
        if not headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
