#!/usr/bin/env python3
"""Helper script to prepare & deploy FFSD Real-Data assets onto comma 4:
  1) Deploys nationwide South Korea v2 Rich OSM SQLite DB (`/data/media/0/ffsd_korea_roads_full.sqlite`, ~565 MB)
  2) Optionally installs CPU-only `onnxruntime` on comma 4 and uploads lightweight `ffsd_yolo11n.onnx`
     (`/data/media/0/ffsd_yolo11n.onnx`) for CPU-isolated pedestrian/cyclist/truck detection.

Usage examples:
  # Check comma 4 readiness via SSH:
  python tools/setup_ffsd_on_comma.py --host comma@192.168.43.1 --check

  # Upload built 565 MB Korea OSM DB (+ optional ONNX model) to comma 4:
  python tools/setup_ffsd_on_comma.py --host comma@192.168.43.1 \\
      --osm-db openpilot/selfdrive/controls/neokii/hud_assets/ffsd_korea_roads_full.sqlite
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys


def _run(cmd: list[str]) -> int:
  print("$", " ".join(cmd))
  return subprocess.call(cmd)


def main() -> None:
  ap = argparse.ArgumentParser(description="Check/deploy FFSD Korea OSM DB and CPU-only YOLO ONNX model on comma 4.")
  ap.add_argument("--host", default="comma@192.168.43.1", help="comma 4 SSH target")
  ap.add_argument("--key", default="", help="Optional SSH private key path")
  ap.add_argument("--check", action="store_true", help="Check installed assets & onnxruntime on comma 4")
  ap.add_argument("--osm-db", default="", help="Local ffsd_korea_roads_full.sqlite path to upload")
  ap.add_argument("--onnx-model", default="", help="Local ffsd_yolo11n.onnx path to upload")
  ap.add_argument("--install-ort", action="store_true", help="Install CPU-only onnxruntime in comma 4 Python env")
  args = ap.parse_args()

  ssh_base = ["ssh"]
  scp_base = ["scp"]
  if args.key:
    ssh_base += ["-i", args.key]
    scp_base += ["-i", args.key]

  if args.check:
    remote_cmd = (
      "python3 -c \""
      "import os; "
      "p_full='/data/media/0/ffsd_korea_roads_full.sqlite'; "
      "print('OSM_FULL_DB:', os.path.isfile(p_full), round(os.path.getsize(p_full)/1048576,1) if os.path.isfile(p_full) else 0, 'MB'); "
      "print('YOLO_ONNX:', os.path.isfile('/data/media/0/ffsd_yolo11n.onnx')); "
      "print('DIAG_LOG:', os.path.isfile('/data/media/0/ffsd_diag_log.jsonl')); "
      "try:\n import onnxruntime as ort; print('ORT:', ort.__version__, ort.get_available_providers())\n"
      "except Exception as e:\n print('ORT: MISSING', e)"
      "\""
    )
    sys.exit(_run(ssh_base + [args.host, remote_cmd]))

  if args.osm_db:
    if not os.path.isfile(args.osm_db):
      raise SystemExit(f"OSM DB not found: {args.osm_db}")
    rc = _run(scp_base + [args.osm_db, f"{args.host}:/data/media/0/ffsd_korea_roads_full.sqlite.tmp"])
    if rc != 0:
      sys.exit(rc)
    rc = _run(ssh_base + [args.host, "mv -f /data/media/0/ffsd_korea_roads_full.sqlite.tmp /data/media/0/ffsd_korea_roads_full.sqlite && sync"])
    if rc != 0:
      sys.exit(rc)

  if args.onnx_model:
    if not os.path.isfile(args.onnx_model):
      raise SystemExit(f"ONNX model not found: {args.onnx_model}")
    rc = _run(scp_base + [args.onnx_model, f"{args.host}:/data/media/0/ffsd_yolo11n.onnx"])
    if rc != 0:
      sys.exit(rc)

  if args.install_ort:
    rc = _run(ssh_base + [args.host, "pip install --no-cache-dir onnxruntime"])
    if rc != 0:
      sys.exit(rc)

  print("Done. Verify with --check or open nPilot Web Control Center -> TURZX 외장 HUD.")


if __name__ == "__main__":
  main()
