# 技术报告

`report.tex` 是公开版技术报告, 署名 GitHub 用户名 `HoseaChern`,
同时覆盖 `FlightCtrl_STM32` 与 `FlightCtrl_Gazebo` 两个仓库的工作.

## 构建

需要 XeLaTeX 与 ctex 宏包:

```bash
cd docs/report
xelatex report.tex
xelatex report.tex
```

或使用:

```bash
latexmk -xelatex report.tex
```

生成的 `report.pdf` 不进入版本库.

## 公开版与真实署名版

公开版直接构建 `report.tex`, 作者为 GitHub 用户名 `HoseaChern`.

真实署名版先确认 `report-secrets.tex` 中的 `\AuthorRealName`, 再构建 `report-real.tex`:

```bash
xelatex report-real.tex
xelatex report-real.tex
```

输出 `report-real.pdf`, 作者为真实姓名.

`report-secrets.tex` 保存真实姓名与学号, 已被
`docs/report/.gitignore` 忽略, 不进入版本库. `report-real.tex` 只设置构建标志,
可以入库; 真实姓名仍只在 secrets 文件中.

## 内容结构

摘要, 引言, 需求与总体设计, 硬件与软件平台, 方法, 实现与验证, 讨论, 结论, 总结与展望, 代码可用性, 参考文献.
