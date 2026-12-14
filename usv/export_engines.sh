#!/usr/bin/env bash
# Build TensorRT FP16 engines for BOTH models ON the Jetson (run inside the
# Ultralytics Jetson container). Engines are device/TensorRT-version specific —
# they must be built here, not on the dev machine.
#
# Usage:   bash export_engines.sh [IMGSZ]      # IMGSZ default 640
#   DET / SEG env vars override the .pt paths.
set -e

IMGSZ="${1:-640}"
DET="${DET:-detect.pt}"
SEG="${SEG:-segment.pt}"

echo ">> Exporting DETECT  ($DET)  imgsz=$IMGSZ  FP16"
yolo export model="$DET" format=engine half=True imgsz="$IMGSZ" device=0

echo ">> Exporting SEGMENT ($SEG)  imgsz=$IMGSZ  FP16"
yolo export model="$SEG" format=engine half=True imgsz="$IMGSZ" device=0

echo ">> Done. Engines written next to the .pt files:"
echo "   ${DET%.pt}.engine"
echo "   ${SEG%.pt}.engine"
echo ">> Run inference:  python usv_realtime.py --det ${DET%.pt}.engine --seg ${SEG%.pt}.engine --source 0 --imgsz $IMGSZ"
