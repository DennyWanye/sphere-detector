#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
INPUT_DIR="${SCRIPT_DIR}/inputData"
OUTPUT_DIR="${SCRIPT_DIR}/outputs"
VENV_DIR="${SCRIPT_DIR}/.venv"
PYTHON="${VENV_DIR}/bin/python"

# ---------- 环境检查 ----------
if [ ! -d "${VENV_DIR}" ]; then
    echo "[初始化] 创建虚拟环境..."
    python3 -m venv "${VENV_DIR}"
    "${PYTHON}" -m pip install --quiet -e "${SCRIPT_DIR}[occ]" 2>/dev/null \
        || "${PYTHON}" -m pip install --quiet -e "${SCRIPT_DIR}"
    echo "[初始化] 环境准备完毕"
fi

# ---------- 输入检查 ----------
if [ ! -d "${INPUT_DIR}" ]; then
    mkdir -p "${INPUT_DIR}"
    echo "请将 STEP/STP 文件放入 inputData/ 目录后重新运行本脚本"
    exit 0
fi

FILE_COUNT=$(find "${INPUT_DIR}" -type f \( -iname "*.stp" -o -iname "*.step" \) | wc -l | tr -d ' ')
if [ "${FILE_COUNT}" -eq 0 ]; then
    echo "inputData/ 目录中未发现 STEP/STP 文件，请放入文件后重新运行"
    exit 0
fi

# ---------- 执行检测 ----------
echo "=========================================="
echo "  三维球体特征识别检测"
echo "=========================================="
echo "输入目录: ${INPUT_DIR}"
echo "输出目录: ${OUTPUT_DIR}"
echo "待检测文件: ${FILE_COUNT} 个"
echo ""

PYTHONPATH="${SCRIPT_DIR}/src" "${PYTHON}" -m visual_recognition "${INPUT_DIR}" --batch -o "${OUTPUT_DIR}"

echo ""
echo "=========================================="
echo "  检测完成"
echo "=========================================="
echo "结果已输出到: ${OUTPUT_DIR}/"
echo ""
echo "输出内容说明："
echo "  point_clouds/sphere_*.xyz  — 每个球面的标记点云"
echo "  review/*.merged.xyz        — 合并后的球面标记点云"
echo "  review/*.scene_overlay.step — 带红色球面标记的叠加STEP文件"
