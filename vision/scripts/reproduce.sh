#!/usr/bin/env bash
# 從零重現本次的資料、訓練、評估與合成驗證（CPU 約 3–4 小時；有 GPU 會快很多）。
# 需要網路：pypi、github.com、huggingface.co（含 us.aws.cdn.hf.co）。
set -euo pipefail
cd "$(dirname "$0")/.."
PY=.venv/bin/python
$PY -m pcb_vision.env
# 1) 公開資料（登記在 configs/sources，下載後驗 SHA-256）
$PY -m pcb_vision.data.download rf100_pcb parsa_hr
# 2) 建置資料集（類別映射 / QA / 去重 / 分組切分 / 統計）
$PY -m pcb_vision.data.build configs/datasets/l1l3_rf100.yaml
$PY -m pcb_vision.data.build configs/datasets/l1_parsa_hr.yaml
$PY -m pcb_vision.synth.ic_pins --out data/built/synth_pins --n 800 --seed 0
# 3) 訓練 A（L1+L3 偵測，真實 RF100）與 B（L3 引腳關鍵點，合成）；含自動評估與 ONNX 匯出
$PY -m pcb_vision.train configs/train/l1l3_rf100_yolo11n.yaml
$PY -m pcb_vision.train configs/train/l3_synth_pins_pose_yolo11n.yaml
# 4) 強健性（真實測試集 + 人為擾動）
$PY -m pcb_vision.robustness runs/detect/l1l3_rf100_yolo11n_640/weights/best.pt data/built/l1l3_rf100/data.yaml
# 5) 合成驗證：OpenCV 精定位、關鍵點模型、KiCad 端到端修正
mkdir -p data/raw/kicad_demos
curl -sSfL -o data/raw/kicad_demos/StickHub.kicad_pcb \
  https://raw.githubusercontent.com/KiCad/kicad-source-mirror/0658b9ab6fbbdc148deb275d9ecb5020500edfbf/demos/stickhub/StickHub.kicad_pcb
$PY -m pcb_vision.synth.eval_refine --n 40 --out reports/refine_synth.json
$PY -m pcb_vision.synth.eval_refine --n 40 --prior --out reports/refine_synth_prior.json
$PY -m pcb_vision.synth.eval_pose runs/pose/l3_synth_pins_yolo11n_pose_384/weights/best.pt --out reports/pose_vs_refine_synth.json
$PY -m pcb_vision.synth.eval_correction data/raw/kicad_demos/StickHub.kicad_pcb --out reports/correction_synth_stickhub_bare.json
$PY -m pcb_vision.synth.eval_correction data/raw/kicad_demos/StickHub.kicad_pcb --bodies --classes test_point connector \
  --out reports/correction_synth_stickhub_populated.json
# 6) 單元測試
$PY -m pytest -q tests
