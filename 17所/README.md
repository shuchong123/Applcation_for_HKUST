# 17所项目 README

## 项目概况

17所项目围绕**复杂三维地形下的固定翼路径规划、多机协同与全数字仿真**展开。现有材料覆盖 X8 固定翼仿真接入、场景地图处理、二维与三维规划原型、约束 Lazy Theta* 实验，以及设计说明、研究报告和论文稿。

项目目录汇集了工程包、算法迭代和实验材料。查工程对接看 [17](17/)，查三维规划对比看 [final_test_3d_9](final_test_3d_9/)，查项目设计和研究总结看 [报告](报告/)。

## 项目流程与实际工作

| 环节 | 做了什么 | 留下的材料 |
| --- | --- | --- |
| 1. 搭建仿真环境 | 集成 X8 固定翼模型、JSBSim 飞行动力学和 AirSim 场景。工程说明记录了位置控制，以及高度、航向角和速度控制两类接口。 | [X8 接口说明](17/Fixedwing-x8/readme.md)，`17/AirSim/`，`17/WindowsNoEditor/` |
| 2. 处理场景地图 | 保存城市场景、密集丘陵和丛林的体素地图与点云。研究分支中还保留了体素读取、坐标转换、地表重建和网格导出的试验。 | `final_test_3d_11/final_test_3d_11/map_model/`， [final_3d-6](final_3d-6/) |
| 3. 验证和平滑二维路径 | 在平面场景中试验障碍处理、圆弧过渡和路径可视化，保留了二维规划代码、演示脚本和输出图。 | [平面路径分析](平面路径分析/)， [最终版](最终版/)， [final_2](final_2/) |
| 4. 研究三维规划 | 在体素地形中开展三维搜索和路径平滑实验。一组独立分支试验了双向 Informed RRT、Hybrid RRT、Kinodynamic A* 和 Lazy Theta*。论文分支研究了固定翼转弯与爬降约束下的路径可执行性。 | [3D_Astar_self](3D_Astar_self/)， [final_3d](final_3d/)， [final_3d-6](final_3d-6/)， [论文源码](conference-latex-template/) |
| 5. 组织场景实验和对比 | 为城市、密集丘陵和丛林保存了场景脚本和输入工作簿。实验目录保留 Lazy Theta* 与 A*、RRT 系列的对比、消融和参数分析记录。 | [final_test_3d_9](final_test_3d_9/)，其中有 `excel/` 和 `lazytheta_*.txt` |
| 6. 编写工程和研究材料 | 设计说明记录模块划分、数据流与内外部接口。研究报告记录验证目的、方法和判据。另有阶段稿、调研资料、LaTeX 论文稿、投稿目录和专利相关材料。 | [报告](报告/)， [11.22报告](11.22报告/)， [投稿](投稿/)， [专利](专利/) |

工程包中的 JSBSim 负责计算固定翼状态，AirSim 接收位置和姿态用于场景展示。规划实验目录保存三维场景、路径生成脚本和算法对比记录。两条线可以分别阅读，项目的整体设计和验证口径集中在报告中。

## 目录导航

| 路径 | 用途 |
| --- | --- |
| [17/](17/) | 较完整的 X8 Windows 仿真工程包，含 AirSim 配置、`Fixedwing-x8` Python 代码、`WindowsNoEditor` 场景程序、`x8_fw` 环境和 `s17` 服务端组件。 |
| [17suo/](17suo/) · [17s_hello_world/](17s_hello_world/) | 前者保存另一份 X8 代码和环境快照，后者保存一个小型示例。 |
| [平面路径分析/](平面路径分析/) · [最终版/](最终版/) · [final_2/](final_2/) | 平面规划、路径处理和早期集成脚本。 |
| [3D_Astar_self/](3D_Astar_self/) · `final_3d*` | 独立三维 A* 原型，以及多份三维算法与地图试验快照。注意目录 `final_3d - 5` 与 `final_3d-5` 分别存在。 |
| [final_test_3d_8/](final_test_3d_8/) · [final_test_3d_9/](final_test_3d_9/) · [final_test_3d_11/](final_test_3d_11/final_test_3d_11/) | 三组场景实验快照。`9` 保留的对比日志较集中，另有 `final_test_3d_9 - 副本`。`11` 的代码和数据在同名内层目录。 |
| [南航代码-2/](南航代码-2/) | 含城市、密集丘陵、丛林三个场景的代码，以及《全数字仿真操作手册》。根目录还有对应压缩包。 |
| [gym-jsbsim-master/](gym-jsbsim-master/) · [jsbsim-master/](jsbsim-master/) | 随项目保存的 Gym-JSBSim 和 JSBSim 源码。 |
| [报告/](报告/) · [11.22报告/](11.22报告/) · [国内外研究现状/](国内外研究现状/) · [模板-1116/](模板-1116/) | 设计说明和研究报告的 Word 与 PDF 版本、阶段稿、文献调研及报告模板。 |
| [conference-latex-template/](conference-latex-template/) · [投稿/](投稿/) · [专利/](专利/) · [Screenshots/](Screenshots/) | 论文源码和图表、投稿材料、专利相关文稿及截图。 |
| [readme.md](readme.md) · [requirements.txt](requirements.txt) · [requirements.txt-pl](requirements.txt-pl) | 原 X8 环境移植说明和两份历史依赖清单。 |

## 从哪里开始看

- **了解项目做了什么**。先看 `报告/` 中的《多模式精准协同控制模型设计说明》和《多模式精准协同控制模型研究报告》，再用上表找到对应工程、代码和实验记录。
- **了解固定翼仿真如何接入**。查看 [X8 接口说明](17/Fixedwing-x8/readme.md)。`autopilot.py` 负责自动驾驶接口，`jsbsim_simulator.py` 负责状态转换与仿真平台对接，`init_fw.py` 负责初始化。
- **了解三维规划研究如何验证**。先看 [论文源码目录](conference-latex-template/Executable%203D%20Path%20Planning%20with%20Constrained%20Lazy%20Theta%20Star/)，再对照 [实验目录](final_test_3d_9/) 中的场景脚本、基线、消融与参数分析日志。

## 版本与核查范围

本文根据现存项目目录、X8 原说明、设计说明、研究报告、论文源码和实验文件整理。目录名中的 `最终版`、`final` 和数字后缀沿用原命名。正式交付版本、论文发表状态和专利授权状态有待对应记录确认。

本次核查覆盖文件与文档。仿真环境和历史实验未重新运行。原工程说明记录了机器相关的 JSBSim 资源路径，复现结果以实际环境和对应快照为准。

