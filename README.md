# MoorGuard-FPSO

**深水浮式平台（FPSO）系泊缆状态监测与损伤识别虚拟仪器系统**  
*Real-Time Structural Health Monitoring, Dual-Physics Tension Inversion & Fatigue Prognostics for Deepwater FPSO Mooring Lines*

[![Platform](https://img.shields.io/badge/Platform-LabVIEW%202024%20(32--bit)-F5A623?logo=labview)](https://www.ni.com/en/shop/labview.html)
[![Core Engine](https://img.shields.io/badge/Core%20Engine-C99%20DLL%20(Zero--Dep)-00599C?logo=c)](Source/CoreDLL/MoorGuardCore.c)
[![Standard](https://img.shields.io/badge/Design%20Code-DNV--OS--E301-1E3A8A)](docs/ALGORITHM.md)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

> **项目定位**：课程设计 / 科研训练项目（独立完成，2026.10 – 2026.11）  
> **所属背景**：江苏科技大学海洋学院 · 电子信息工程专业 | **Author**: 情系 (Qingxi)

---

## 1. 项目简介 / Overview

**MoorGuard-FPSO** 是一套面向 **300 m 水深浮式生产储卸油装置（FPSO）/ 半潜式平台** 四缆悬链线系泊系统的实时状态监测与损伤识别虚拟仪器软件。

针对深水系泊缆水下直接测力成本高、单一倾角传感器零漂易引发误报警停产、强海浪背景下早期断丝冲击难以捕获等工程痛点，本项目采用 **LabVIEW 2024 + C99 高性能动态链接库（`MoorGuardCore.dll`）混合封装架构**，构建了涵盖**多海况耦合动力学仿真 → 多维时频特征提取 → 双物理原理张力冗余互校 → 四维融合损伤诊断 → DNV-OS-E301 雨流疲劳寿命评估 → 黑匣子录波回放与一键 HTML 决策报告**的完整健康监测与预测性维护（SHM / PHM）闭环。

*MoorGuard-FPSO is a hybrid LabVIEW + C99 virtual instrument for real-time condition monitoring and damage identification of a 4-line catenary mooring system at 300 m water depth. By cross-validating static catenary inclination tension ($T_A$) against vibration-based fundamental frequency tension ($T_B$), the system reliably distinguishes inclinometer zero-drift from structural stiffness/corrosion degradation while capturing transient wire-break/snap-load impulses via 4th-order Butterworth high-pass kurtosis and predicting remaining useful life (RUL) under DNV-OS-E301.*

### 核心技术指标

| 维度 | 核心能力与实测指标 |
| :--- | :--- |
| **混合编程架构** | LabVIEW 单循环 200 ms 事件状态机 + 零外部依赖 C99 核心 DLL（6 个标准 `__cdecl` 接口 `.lvlib` 封装） |
| **双法张力反演精度** | 悬链线倾角法 $T_A$ 误差 **< 0.01%**；2048 点汉宁窗 FFT + 对数抛物线插值频率法 $T_B$ 误差 **< 0.8%** |
| **防误报与诊断能力** | 覆盖 **7 类状态码**（健康 / 倾角零漂防误报 / 腐蚀退化 / 断丝冲击 / 松弛 Snap / ULS 超限 / 断缆失效），6 大工况测试识别准确率 **100%** |
| **实时信号处理** | 100 Hz 采样、2048 点滑窗（$\Delta f = 0.0488\text{ Hz}$）、30×120 STFT 实时瀑布图、8 Hz 4 阶巴特沃斯高通峭度提取 |
| **疲劳寿命与交付闭环** | ASTM 四点法雨流计数 + DNV-OS-E301 Miner 累积损伤与 RUL 预测；CSV 黑匣子录波回放 + 一键 HTML 中文诊断报告 |

---

## 2. 系统架构 / System Architecture

```mermaid
flowchart LR
    subgraph UI["LabVIEW 2024 表现层 (MG_Main.vi · 单循环 200ms 事件状态机)"]
        P1["1. 数字孪生大屏\n(4缆悬链线 + 漂移雷达)"]
        P2["2. 工程仿真控制台\n(海况与6类故障注入)"]
        P3["3. 时频分析实验室\n(时程/FFT/STFT瀑布图)"]
        P4["4. 损伤诊断中心\n(双法校核 + 7类状态码)"]
        P5["5. 雨流疲劳寿命\n(应力幅直方图 + RUL)"]
        P6["6. 黑匣子与报告\n(CSV回放 + HTML报告)"]
    end

    subgraph WRAP["项目库跨语言封装层 (MoorGuardCore.lvlib · CLFN)"]
        V1["MG Reset.vi"]
        V2["MG Step.vi"]
        V3["MG Control.vi"]
        V4["MG Get Diagnosis.vi"]
        V5["MG Get Visuals.vi"]
        V6["MG Export Storage.vi"]
    end

    subgraph CORE["C99 核心计算引擎 (MoorGuardCore.dll · 零外部依赖)"]
        C1["JONSWAP 波流耦合仿真\n& 悬链线几何求解"]
        C2["2048点基2 FFT / 4阶高通\n峭度 K / STFT 瀑布图"]
        C3["双法张力互校 (TA vs TB)\n四维融合诊断 & HI 评估"]
        C4["ASTM 雨流计数 &\nDNV-OS-E301 Miner 寿命"]
        C5["CSV 录波落盘 &\nHTML 模板报告渲染"]
    end

    UI <--> WRAP
    WRAP <--> CORE
```

---

## 3. 核心功能与运行效果展示 / Showcase

### 3.1 数字孪生态势监控：正常作业 vs 断缆失效动态对比

正常作业状态下 4 根悬链线对称分布、张力稳定于 ~1950 kN（$\text{HI} = 100$）；注入 L1 断缆故障后，数字孪生侧视图实时呈现 L1 缆垂直坠落海底过程，俯视雷达清晰记录平台急速失稳漂移至 $(-18.15\text{ m}, -17.87\text{ m})$ 且对角 L4 缆联动松弛（$\text{HI}$ 骤降至 24）。

| 正常作业态（综合健康分 HI = 100） | L1 断缆失效紧急报警态（L1 垂直下坠，HI = 24） |
| :---: | :---: |
| ![Normal Digital Twin](docs/images/01_digital_twin_normal.png) | ![Line Break Digital Twin](docs/images/02_digital_twin_linebreak.png) |

---

### 3.2 多维时频分析与双法张力防误报验证

- **断丝冲击时频捕获（左图）**：静态张力波动极小时，STFT 时频瀑布图在冲击发生时刻清晰呈现贯穿全频带的垂直高亮瞬态冲击条纹，配合高通峭度 $K$ 跃升实现早期微弱断丝捕捉。
- **传感器零漂防误报（右图）**：L1 倾角传感器发生零漂导致 $T_A$ 单侧下降至 1564.5 kN，而独立反演的振动频率法 $T_B$ 仍稳定在 1960.3 kN，双曲线清晰分叉，系统精准识别为**诊断码 1（倾角传感器漂移·防误报）**，避免错误停产。

| 断丝冲击：FFT 功率谱 + STFT 实时瀑布图 | 传感器漂移防误报：TA vs TB 双法分叉校核 |
| :---: | :---: |
| ![STFT Waterfall](docs/images/03_time_freq_waterfall.png) | ![Sensor Drift Anti-False-Alarm](docs/images/04_diag_sensor_drift.png) |

---

### 3.3 雨流疲劳寿命评估与黑匣子历史回放

| DNV-OS-E301 雨流应力幅分布与剩余寿命 (RUL) | 黑匣子 CSV 四缆历史张力回放（0~320 s） |
| :---: | :---: |
| ![Rainflow Fatigue](docs/images/05_fatigue_rainflow.png) | ![Blackbox Replay](docs/images/06_blackbox_replay.png) |

---

### 3.4 一键生成中文 HTML 诊断报告与主程序框图

<p align="center">
  <img src="docs/images/07_html_report.png" width="76%" alt="Auto-generated HTML Diagnostic Report" />
</p>

<p align="center">
  <img src="docs/images/08_block_diagram_main.png" width="90%" alt="LabVIEW Main Block Diagram" />
</p>

> 更多完整系统图文方案可查看仓库内置文档：[docs/MoorGuard_FPSO_项目图文介绍.pdf](docs/MoorGuard_FPSO_项目图文介绍.pdf) 与算法数学推导文档：[docs/ALGORITHM.md](docs/ALGORITHM.md)。

---

## 4. 六大典型工况全链路验证结果 / Verification

通过独立 C 单元测试驱动 `Tests/fn_harness.c` 对 6 种典型深水工况开展 180 s 连续仿真验证（完整汇总日志见 [`Tests/results/summary.txt`](Tests/results/summary.txt)，6 张工况对比曲线图位于 [`Tests/results/`](Tests/results/)）：

| 测试工况 | 目标缆 $T_A$ (kN) | 目标缆 $T_B$ (kN) | 一阶基频 $f_1$ (Hz) | 高通峭度 $K$ | 诊断码 / 综合 $\text{HI}$ | L1 预计寿命 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **正常作业 (L1)** | 2210.2 (-0.00%) | 2218.3 (+0.36%) | 1.428 | 3.33 | `0` 健康 / 100.0 | 117.1 年 |
| **台风松弛冲击 (L3)** | 930.5 (-0.00%) | 878.8 (-5.56%) | 0.899 | **70.79** | `4` 松弛冲击 / 51.2 | 4.0 年 |
| **腐蚀附着退化 (L1)** | 2210.3 (+0.00%) | **1419.8 (-35.76%)** | **1.142** | 2.76 | `2` 腐蚀退化 / 62.6 | 117.9 年 |
| **倾角传感器漂移 (L1)** | **1735.2 (-21.49%)** | 2218.4 (+0.37%) | 1.428 | 3.19 | `1` 漂移防误报 / 86.0 | 66.0 年 |
| **瞬态断丝冲击 (L1)** | 2210.2 (-0.00%) | 2218.4 (+0.36%) | 1.428 | **54.99** | `3` 断丝冲击 / 65.0 | 119.1 年 |
| **断缆失效 (L1)** | **458.0 (+1.78%)** | **451.9 (+0.42%)** | **0.644** | 2.66 | `6` 断缆失效 / 24.0 | 3.6 年 |

---

## 5. 目录结构 / Repository Structure

```text
MoorGuard-FPSO/
├── MoorGuard_FPSO.lvproj            # LabVIEW 2024 主工程文件
├── Config/                          # 物理/门限配置文件与 HTML 诊断报告模板
│   ├── system_config.ini
│   ├── report_template.html
│   └── MoorGuard_FPSO.ico
├── Source/
│   ├── MG_Main.vi                   # 顶层主控 VI（单循环 200ms 事件状态机）
│   ├── Core/MG_Core.lvlib           # 枚举类型定义库
│   ├── CoreDLL/                     # 零依赖 C99 核心算法库与编译脚本
│   │   ├── MoorGuardCore.h
│   │   ├── MoorGuardCore.c
│   │   ├── MoorGuardCore.dll        # 预编译 32 位 DLL（开箱即用）
│   │   └── Makefile
│   ├── CoreLib/                     # CLFN 跨语言封装项目库与 6 个标准子 VI
│   │   ├── MoorGuardCore.lvlib
│   │   └── VIs/                     # Reset / Step / Control / GetDiagnosis / GetVisuals / ExportStorage
│   └── FormulaNode/                 # 7 个公式节点模块化参考实现 (FN01~FN07)
├── Tests/                           # C 独立回归测试与 Python 绘图验证脚本
│   ├── fn_harness.c
│   ├── plot_results.py
│   └── results/                     # 6 工况验证汇总与对比曲线图
├── Docs_Reports/
│   └── sample_report.html           # 生成报告示例
└── docs/
    ├── ALGORITHM.md                 # 核心物理模型、信号处理与融合诊断算法详述
    ├── MoorGuard_FPSO_项目图文介绍.pdf
    └── images/                      # README 展示截图
```

---

## 6. 快速开始 / Quick Start

### 方式 A：直接运行 LabVIEW 虚拟仪器（推荐）
1. 环境要求：**NI LabVIEW 2024（32-bit，Windows）**。
2. 克隆仓库并双击打开根目录下的 `MoorGuard_FPSO.lvproj`。
3. 打开 `Source/MG_Main.vi`，点击左上角运行按钮，在主界面点击 **「开始监测」** 即可体验 6 大功能页面。
   > **提示**：若需启用黑匣子 CSV 录波或一键生成 HTML 报告，请在程序框图 `[0] 超时` 与 `[4] 一键生成HTML报告` 分支中将路径常量调整为你本机的 `Config/report_template.html` 与 `Docs_Reports/` 目录。

### 方式 B：独立编译 C 核心库与运行 6 工况回归测试（无需 LabVIEW）
环境要求：**MinGW GCC（32-bit）** 与 **Python 3（matplotlib）**：

```bash
# 1. 重新编译 32 位 MoorGuardCore.dll
cd Source/CoreDLL
gcc -std=gnu99 -O2 -shared -static-libgcc MoorGuardCore.c -o MoorGuardCore.dll -lm

# 2. 编译并运行 6 大工况 180s 回归测试
cd ../../Tests
gcc -std=gnu99 -O2 fn_harness.c -o fn_harness.exe -lm
./fn_harness.exe

# 3. 绘制 6 工况四子图验证曲线（输出至 Tests/results/plot_*.png）
python plot_results.py
```

---

## 7. 开源协议 / License

本项目基于 [MIT License](LICENSE) 开源，欢迎海洋工程、测控与信号处理方向同学交流探讨。
