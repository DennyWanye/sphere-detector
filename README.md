# 三维球体特征识别检测算法 / 3D Sphere Feature Detection

[![Python 3.11+](https://img.shields.io/badge/python-3.11+-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](./LICENSE)

基于 STEP/STP 三维 CAD 文件的球面特征自动识别、标记和点云生成工具。

A 3D CAD analysis tool that automatically detects spherical features in STEP/STP files and generates marked point clouds.

---

## 功能特性 / Features

- ✅ **双检测路径** — OCC B-Rep 标准识别 + BSpline 曲率分析（覆盖 CAD 导出差异）
- ✅ **多类球面支持** — 标准球体、半球、部分球体、多球结构
- ✅ **智能干扰过滤** — 自动剔除圆柱、R 角、非光滑球面等干扰结构
- ✅ **标记点云输出** — xyz 点云文件 + 带红色球面标记的 STEP 叠加文件
- ✅ **一键批量处理** — 单文件、目录批量、基准测试三种模式

- **Dual detection paths** — OCC B-Rep standard + BSpline curvature analysis
- **Multi-type spheres** — full spheres, hemispheres, partial spheres, multi-sphere
- **Smart interference filtering** — cylinders, fillets, R-angles, non-smooth patches
- **Marked point cloud export** — xyz files + colored STEP overlay
- **One-click batch processing** — single file, directory batch, benchmark modes

## 性能指标 / Performance Metrics

在 50 个标注样本（30 含球面 + 20 无球面）上的实测指标：

| 指标 Metric | 要求 Target | 实测 Actual |
|------|------|------|
| 准确率 Accuracy | ≥ 95% | **100%** |
| 误检率 False Positive Rate | ≤ 3% | **0%** |
| 漏检率 False Negative Rate | = 0 | **0%** |

## 快速开始 / Quick Start

### 方式一：一键运行脚本（推荐 / Recommended）

```bash
# 1. 克隆仓库 / Clone
git clone https://github.com/DennyWanye/sphere-detector.git
cd sphere-detector

# 2. 将 STEP/STP 文件放入 inputData/ 目录
# Put your STEP/STP files into inputData/

# 3. 一键运行（首次会自动安装依赖）/ Run (auto-installs deps on first run)
./run.sh
```

检测结果会输出到 `outputs/` 目录，保留与 `inputData/` 相同的子目录结构。
Results are saved to `outputs/` with the same folder structure as `inputData/`.

### 方式二：手动安装使用 / Manual Installation

```bash
# 创建虚拟环境 / Create venv
python3 -m venv .venv
./.venv/bin/python -m pip install -e ".[occ]"

# 单文件检测 / Single file
PYTHONPATH=src ./.venv/bin/python -m visual_recognition ./inputData/part.stp -o ./outputs/case_001

# 批量检测 / Batch mode
PYTHONPATH=src ./.venv/bin/python -m visual_recognition ./inputData --batch -o ./outputs
```

## 输出说明 / Output Format

每个检测文件生成以下内容 / Each input produces:

```
outputs/<相同子目录>/<文件名>/
├── point_clouds/
│   ├── sphere_<id>.xyz          ← 每个球面的独立 xyz 点云
│                                    Individual xyz point cloud per sphere
├── review/
│   ├── <文件名>.detected_spheres_merged.xyz    ← 所有球面合并的点云
│                                                  Merged point cloud of all spheres
│   └── <文件名>.scene_overlay.step             ← 原始模型 + 红色球面标记
│                                                  Original model + red sphere markers
```

`.xyz` 文件格式为空格分隔的三列：`x y z`（毫米 mm）。

## 技术架构 / Architecture

### 双检测路径 / Dual Detection Paths

```
STEP/STP 文件
     │
     ├─► 路径 1: OCC B-Rep 标准检测 (occ_detector.py)
     │   遍历 B-Rep 面，筛选 GeomAbs_Sphere 类型
     │   计算精确面积、UV 采样、法向对齐、径向误差
     │
     └─► 路径 2: BSpline 曲率分析检测
         对 BSpline/旋转面进行主曲率分析
         k1 ≈ k2（恒定）= 球面
         最小二乘拟合得到精确球心和半径
     │
     ▼
     候选球面合并 → 干扰过滤 → 球面区域采样 → xyz 点云输出
```

### 干扰过滤规则 / Interference Filter Rules

| 干扰类型 | 识别特征 | 过滤阈值 |
|---------|---------|---------|
| 圆角/R 角 Fillet | 小半径 + 低覆盖 | r<1mm 且 cov<12% |
| BSpline 过渡面 Blend | BSpline 邻接 + 中等覆盖 | cov<28% |
| 非光滑球面 Non-smooth | Sphere+Torus 邻接 | r<1.5mm |
| 微圆角 Micro fillet | 极小半径 + BSpline | r<0.15mm |

## 项目结构 / Project Structure

```
.
├── src/visual_recognition/      # 核心算法源码 / Core algorithm
│   ├── occ_detector.py          # OCC B-Rep + 曲率检测
│   ├── detector.py              # 检测路径分发
│   ├── filters.py               # 干扰过滤规则
│   ├── exporters.py             # 点云与 STEP 输出
│   ├── geometry.py              # 几何工具函数
│   ├── models.py                # 数据模型
│   ├── config.py                # 配置参数
│   ├── step_parser.py           # STEP 文本解析（降级路径）
│   ├── benchmark.py             # 基准测试
│   ├── evaluate.py              # 批量评估
│   └── cli.py                   # 命令行入口
├── benchmark/                   # 基准测试与合成夹具
├── tests/                       # 单元测试
├── inputData/                   # 放置输入文件的目录
├── outputs/                     # 检测结果输出目录
├── run.sh                       # 一键启动脚本
└── pyproject.toml
```

## 依赖 / Dependencies

- **Python** >= 3.11
- **cadquery-ocp** == 7.9.3.1 （推荐 / Recommended，提供 OCC 精确 B-Rep 分析）

## 测试 / Testing

```bash
# 运行单元测试 / Run unit tests
PYTHONPATH=src ./.venv/bin/python -m unittest tests.test_smoke -v

# 运行基准测试 / Run benchmark
PYTHONPATH=src ./.venv/bin/python -m visual_recognition dummy \
    --benchmark ./benchmark/ground_truth.json \
    -o ./outputs/benchmark
```

## 许可证 / License

[MIT License](./LICENSE) © 2026 DennyWanye

## 贡献 / Contributing

Issues 和 Pull Requests 欢迎！/ Issues and PRs welcome!

如果这个项目对你有帮助，请点个 ⭐ 支持一下！
If this project helps you, please give it a ⭐!
