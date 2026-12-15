# 技术报告

`report.tex` 覆盖 `FlightCtrl_STM32` 与 `FlightCtrl_Gazebo` 两个仓库的工作.

## 构建

需要 XeLaTeX 与 ctex 宏包:

```bash
cd docs/report
xelatex report.tex
xelatex report.tex
xelatex report.tex
```

或使用:

```bash
latexmk -xelatex report.tex
```

生成的 `report.pdf` 不进入版本库.

## 图

`figures/loop_*.pdf` 由 `tools/control_analysis.py` 的传递函数模型生成,
覆盖角速度环, 姿态角环, 高度环与水平速度环; `figures/identify.pdf` 由脚本按
参数辨识数据生成. 重新生成:

```bash
python3 docs/report/make_figures.py
```

模型与指标计算仍由 `tools/control_analysis.py` 提供, 脚本只调整画布尺寸与字号。

## 内容结构

摘要, 引言, 总体设计, 下位机飞控, 上位机 HIL 仿真, 通信链路, 讨论, 总结与展望, 代码可用性, 符号表, 参考文献.
