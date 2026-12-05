# 17所项目

本项目研究复杂三维地形中的固定翼路径规划与仿真。工程部分对接 X8 固定翼模型、JSBSim 和 AirSim。算法部分从二维网格规划扩展到三维地形，使用 A* 原型和约束 Lazy Theta* 研究航迹的可执行性，并在城市、密集丘陵和丛林场景中开展对比实验。

## 项目流程与材料

| 环节 | 完成的工作 | 仓库入口 |
| --- | --- | --- |
| 仿真接入 | 使用 JSBSim 计算固定翼状态，通过 AirSim 展示位置和姿态。 | [X8 环境移植说明](X8_环境移植说明.md) |
| 二维规划 | 实现平面 A* 网格搜索，开展障碍处理和路径平滑试验。 | [最终版](最终版/) |
| 三维规划 | 开发独立三维 A* 原型，在体素地形中试验约束 Lazy Theta*。 | [三维 A* 原型](3D_Astar_self/)，[final_test_3d_11](final_test_3d_11/final_test_3d_11/) |
| 场景与实验 | 保存三类仿真场景的体素地图和点云，以及算法对比、消融和参数记录。 | [地图数据](final_test_3d_11/final_test_3d_11/map_model/)，[实验日志](final_test_3d_9/) |
| 论文整理 | 记录固定翼转弯和爬降约束、算法设计及实验结果。 | [论文 PDF、LaTeX 源码及配图](conference-latex-template/Executable%203D%20Path%20Planning%20with%20Constrained%20Lazy%20Theta%20Star/) |

## 最终版

[最终版](最终版/) 是原项目中独立命名的文件夹，保存二维路径规划阶段的材料。仓库收录了 [二维 A* 实现](最终版/A2d2.py)、[体素读写模块](最终版/binvox_rw.py) 和 [地图样例](最终版/map_model/)。其中地图样例包括城市、连续山地、丘陵和丛林。

## final_test_3d_11

[final_test_3d_11](final_test_3d_11/final_test_3d_11/) 保留原来的两层同名目录结构，包含三维地形规划实验材料。可从 [粗分辨率 Lazy Theta* 实现](final_test_3d_11/final_test_3d_11/Lazy_theta_star_coarse.py)、[测试和可视化脚本](final_test_3d_11/final_test_3d_11/test_lazy_theta_star.py) 及 [地图目录](final_test_3d_11/final_test_3d_11/map_model/) 开始阅读。测试脚本仍引用原机器的 E 盘路径，本地运行前需将地图路径指向本目录下的 `map_model/`。

## 材料范围

此仓库存放申请展示所用的通用规划代码、场景数据、实验日志和论文材料。原工程中的完整仿真环境、服务端组件、任务场景配置和内部报告留在原始项目目录。目录名沿用原项目命名。历史实验和全数字仿真本次未重新运行。

