#!/usr/bin/env bash
# ==============================================================================
# build_trt_engine.sh —— 在 Orin Nano (JetPack 6.2.1) 容器内将 .onnx 编译为 FP16 .engine
# 运行平台：Nano-A vision 容器内（严禁把生成的 .engine 提交回 Git！）
# 用法：
#   bash scripts/build_trt_engine.sh [onnx路径] [workspace_mb]
# 示例：
#   bash scripts/build_trt_engine.sh models/armor_detector/best_256n_legacy2026.onnx 1024
# ==============================================================================
set -euo pipefail

ONNX_PATH="${1:-models/armor_detector/best_256n_legacy2026.onnx}"
WORKSPACE_MB="${2:-1024}"

if [[ ! -f "${ONNX_PATH}" ]]; then
  echo "[ERROR] 未找到输入 ONNX 文件: ${ONNX_PATH}"
  exit 1
fi

ENGINE_PATH="${ONNX_PATH%.onnx}.engine"

TRTEXEC_BIN=""
for candidate in "/usr/src/tensorrt/bin/trtexec" "$(command -v trtexec 2>/dev/null || true)"; do
  if [[ -n "${candidate}" && -x "${candidate}" ]]; then
    TRTEXEC_BIN="${candidate}"
    break
  fi
done

if [[ -z "${TRTEXEC_BIN}" ]]; then
  echo "[ERROR] 当前环境未找到 trtexec，请确认已在 Orin Nano JetPack 6.2.1 vision 容器内执行！"
  exit 1
fi

echo "============================================================"
echo " Building TensorRT FP16 Engine for Orin Nano 8GB"
echo " Input ONNX   : ${ONNX_PATH}"
echo " Output Engine: ${ENGINE_PATH} (gitignored)"
echo " Workspace    : ${WORKSPACE_MB} MiB"
echo "============================================================"

"${TRTEXEC_BIN}" \
  --onnx="${ONNX_PATH}" \
  --saveEngine="${ENGINE_PATH}" \
  --fp16 \
  --memPoolSize="workspace:${WORKSPACE_MB}" \
  --avgRuns=50

echo "[SUCCESS] TensorRT 引擎编译完成: ${ENGINE_PATH}"
