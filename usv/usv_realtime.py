"""Real-time USV perception: overlay water segmentation mask + obstacle detection
boxes, with an FPS readout. Supports TensorRT engine (Jetson), PyTorch .pt
(Raspberry Pi / any CPU), USB webcams, and Pi CSI cameras via picamera2.

Examples:
    # USB camera / video file
    python usv_realtime.py --det detect.engine --source 0 --imgsz 640 --conf 0.15
    # Pi CSI camera (Raspberry Pi 5 with Camera Module)
    python usv_realtime.py --det detect.pt --picam --imgsz 640 --conf 0.15
    # Pi CSI camera with segmentation, higher resolution
    python usv_realtime.py --det detect.pt --seg segment.pt --picam --picam-width 1280 --picam-height 720 --imgsz 640 --conf 0.15 --seg-every 5
    # Orbbec Gemini stereo: RGB on video0, depth on video1 → distance labels
    python usv_realtime.py --det detect.engine --seg segment.engine --source 0 --depth-source 1 --imgsz 960 --conf 0.15

--imgsz MUST match the imgsz the engines were exported at (for .engine), or fit
    your device's compute budget (for .pt — use 640 or lower on Pi 5).
"""
import argparse
import time

import cv2
import numpy as np
from ultralytics import YOLO

try:
    from picamera2 import Picamera2
    HAS_PICAM2 = True
except ImportError:
    HAS_PICAM2 = False


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--det", default=None, help="detection .engine/.pt (omit to skip detection)")
    ap.add_argument("--seg", default=None, help="segmentation .engine/.pt (omit to skip segmentation)")
    ap.add_argument("--source", default="0", help="camera index, video file, or image")
    ap.add_argument("--imgsz", type=int, default=640, help="must match engine export imgsz")
    ap.add_argument("--conf", type=float, default=0.15, help="low conf -> higher recall (safety)")
    ap.add_argument("--device", default="0")
    ap.add_argument("--seg-every", type=int, default=1, help="run segmentation every N frames (>=1) to save compute")
    ap.add_argument("--picam", action="store_true", help="use Pi Camera (CSI) via picamera2 instead of /dev/video")
    ap.add_argument("--picam-width", type=int, default=640, help="Pi Camera capture width")
    ap.add_argument("--picam-height", type=int, default=480, help="Pi Camera capture height")
    ap.add_argument("--depth-source", default=None, type=int,
                    help="depth camera index (e.g. 1 for /dev/video1); adds distance to labels")
    ap.add_argument("--depth-scale", type=float, default=0.001,
                    help="depth pixel value → meters multiplier (Orbbec mm=0.001, RealSense=0.001)")
    ap.add_argument("--save", default=None, help="path to write annotated video")
    ap.add_argument("--no-show", action="store_true", help="headless (no window)")
    return ap.parse_args()


def main():
    args = parse_args()
    if not args.det and not args.seg:
        raise SystemExit("Provide --det and/or --seg")

    det = YOLO(args.det, task="detect") if args.det else None
    seg = YOLO(args.seg, task="segment") if args.seg else None
    det_names = det.names if det else {}     # {0: 'obstacle'} — single class from MODD2

    use_picam = args.picam and HAS_PICAM2
    if use_picam:
        picam2 = Picamera2()
        picam2.configure(picam2.create_preview_configuration(
            main={"size": (args.picam_width, args.picam_height)}))
        picam2.start()
        cap_w, cap_h, cap_fps = args.picam_width, args.picam_height, 30
        print("Pi Camera started: %dx%d @%d fps" % (cap_w, cap_h, cap_fps))
    else:
        src = int(args.source) if args.source.isdigit() else args.source
        cap = cv2.VideoCapture(src)
        if not cap.isOpened():
            raise SystemExit("Cannot open source: %s" % args.source)
        cap_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or 1280
        cap_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or 720
        cap_fps = cap.get(cv2.CAP_PROP_FPS) or 25
        picam2 = None

    # ---- depth camera (optional) ----
    dcap = None
    if args.depth_source is not None:
        dcap = cv2.VideoCapture(args.depth_source)
        if not dcap.isOpened():
            print("WARNING: cannot open depth source %d — depth disabled" % args.depth_source)
            dcap = None
        else:
            dcap.set(cv2.CAP_PROP_CONVERT_RGB, 0)   # get raw 16-bit depth, not YUV
            dcap_w = int(dcap.get(cv2.CAP_PROP_FRAME_WIDTH)) or cap_w
            dcap_h = int(dcap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or cap_h
            print("Depth source %d opened: %dx%d  scale=%.4f m/unit"
                  % (args.depth_source, dcap_w, dcap_h, args.depth_scale))

    writer = None
    if args.save:
        writer = cv2.VideoWriter(args.save, cv2.VideoWriter_fourcc(*"mp4v"), cap_fps, (cap_w, cap_h))

    fps, i, last_water = 0.0, 0, None
    while True:
        if use_picam:
            frame = picam2.capture_array()           # returns RGB
            if frame is None:
                break
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)   # convert RGB -> BGR for OpenCV
        else:
            ok, frame = cap.read()
            if not ok:
                break

        # ---- read depth frame (if available) ----
        depth_frame = None
        if dcap is not None:
            dok, depth_frame = dcap.read()
            if not dok:
                depth_frame = None

        t0 = time.time()

        # ---- compute depth scale factors (depth res may differ from RGB) ----
        if depth_frame is not None:
            dh, dw = depth_frame.shape[:2]
            sx, sy = cap_w / dw, cap_h / dh   # RGB→depth coordinate mapping

        # --- 1) run BOTH models on the ORIGINAL (clean) frame ---
        #     Must infer before drawing: feeding detection the blue mask-overlaid
        #     frame made it detect nothing (the "only segmentation shows" bug).
        det_boxes = []
        if det:
            rd = det.predict(frame, imgsz=args.imgsz, conf=args.conf, device=args.device, verbose=False)[0]
            det_boxes = []
            for b in rd.boxes:
                x1, y1, x2, y2 = b.xyxy[0].int().tolist()
                c = float(b.conf[0])
                k = int(b.cls[0])
                # lookup depth at box center
                dist_str = ""
                if depth_frame is not None:
                    cx_d = int((x1 + x2) / 2 / sx)
                    cy_d = int((y1 + y2) / 2 / sy)
                    cx_d = max(0, min(dw - 1, cx_d))
                    cy_d = max(0, min(dh - 1, cy_d))
                    dv = depth_frame[cy_d, cx_d]
                    if hasattr(dv, "item"):               # numpy scalar / 3ch
                        dv = dv.item()
                    if isinstance(dv, (tuple, list, np.ndarray)):
                        dv = dv[0] if len(dv) > 0 else 0  # 3ch → take first
                    if dv > 0:
                        dist_m = dv * args.depth_scale
                        dist_str = " %.1fm" % dist_m
                det_boxes.append(((x1, y1, x2, y2), c, k, dist_str))
        if seg and i % max(1, args.seg_every) == 0:
            rs = seg.predict(frame, imgsz=args.imgsz, conf=0.5, device=args.device, verbose=False)[0]
            last_water = [p.astype(np.int32) for p in rs.masks.xy] if rs.masks is not None else []

        # --- 2) draw overlays: water mask first, obstacle boxes on top ---
        if seg and last_water:
            ov = frame.copy()
            for poly in last_water:
                if len(poly) >= 3:
                    cv2.fillPoly(ov, [poly], (255, 128, 0))  # BGR
            frame = cv2.addWeighted(ov, 0.35, frame, 0.65, 0)
        for (x1, y1, x2, y2), c, k, dist_str in det_boxes:
            label = "%s %.2f%s" % (det_names.get(k, str(k)), c, dist_str)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(frame, (x1, max(0, y1 - th - 5)), (x1 + tw + 2, y1), (0, 255, 0), -1)
            cv2.putText(frame, label, (x1 + 1, max(11, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

        # --- FPS (exponential moving average) ---
        dt = time.time() - t0
        fps = 0.9 * fps + 0.1 * (1.0 / dt) if dt > 0 else fps
        cv2.putText(frame, "FPS %.1f" % fps, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)

        if writer:
            writer.write(frame)
        if not args.no_show:
            cv2.imshow("USV perception", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        i += 1

    if use_picam:
        picam2.stop()
    else:
        cap.release()
    if dcap is not None:
        dcap.release()
    if writer:
        writer.release()
    cv2.destroyAllWindows()
    print("Stopped after %d frames, ~%.1f FPS" % (i, fps))


if __name__ == "__main__":
    main()
