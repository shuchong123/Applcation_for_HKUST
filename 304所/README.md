# 304 所本科毕设｜多传感器彩色地图重建与目标检测

本项目对应北京理工大学本科毕设《基于多传感器融合的彩色地图重建与目标检测方法研究》（2025 年）。项目用 Livox Avia 激光雷达及其内置 IMU、RGB 相机采集室内数据，完成传感器标定和彩色三维建图，在建图程序中接入二维目标检测与实例分割，并用 TR3D 对室内点云开展三维目标检测实验。

毕设的主要工作是面向自采室内数据完成传感器适配、模型部署、系统接入和实验评估。彩色 SLAM 与三维检测的核心算法分别沿用 R3LIVE 系列与 TR3D。

## 1. 从采集到实验结果

| 步骤 | 做了什么 | 产物与代码证据 |
| --- | --- | --- |
| 1. 采集与标定 | 录制激光雷达、IMU、相机观测，完成相机内参与畸变标定、相机–雷达外参标定。论文第 3 章描述硬件时间同步，第 6 章写明采用 PTP。 | `fyh_biaoding/` 中有标定 bag、图像、点云、相机参数及结果文件。`ws_livox/src/` 保存相机采集、外参标定及 IMU 噪声分析工具。 |
| 2. 彩色三维建图 | 将传感器话题与现场标定参数接入 R3LIVE。激光雷达–惯性里程计（LIO）估计位姿并构建地图几何，视觉–惯性里程计（VIO）利用相机图像跟踪并更新地图点颜色。 | ROS 启动入口为 `r3live_bag.launch`。归档中有彩色点云、运行日志、重建记录及纹理网格。网格重建另有独立 launch。 |
| 3. 二维检测与实例分割 | 将 YOLOv5 模型导出为 ONNX，通过 C++ OpenCV DNN 推理。检测分支输出类别与图像框，分割分支恢复逐实例掩码。比较不同输入尺寸后，集成配置使用 320×320 椅子模型。 | 独立原型在 `yolo_C++*`。在 `r3livefyh_ws_2.2` 的 `r3live_vio.cpp` 中，图像处理链调用 `Image_Object_Detect` 和 `Image_Object_Seg`，模型、类别表和尺寸由 YAML 配置。 |
| 4. 三维目标检测 | 使用 TR3D 在室内点云上预测物体类别和三维框，并检查玻璃反射、点云畸变对结果的影响。S3DIS 配置使用六维点特征和五类物体，即桌、椅、沙发、书柜、板。 | `tr3d/` 保存 S3DIS 数据、配置、权重、训练日志和推理可视化。部分示例同时保留点云 OBJ、预测框 OBJ 和截图。 |
| 5. 整体评估 | 论文第 6 章描述把二维检测结果按相机–雷达外参关联到点云，再与 TR3D 的三维结果交叉验证。 | 当前源码可核实 ROS 节点内的二维推理，以及独立 Python 入口执行的 TR3D 点云推理。二维–三维自动关联、融合结果发布及联合回放入口尚未从归档中确认。 |

## 2. 目录与入口

| 路径 | 内容 |
| --- | --- |
| [毕设论文](10007_基于多传感器融合的彩色地图重建与目标检测方法研究.pdf) | 第 2 章分析 LIO-Livox、VINS-Mono，第 3 章记录标定和建图，第 4 章记录二维部署，第 5 章记录 TR3D 实验，第 6 章总结系统协同与性能。 |
| [fyh_biaoding/](fyh_biaoding/) | 标定采集数据。`1.bag`、`2.bag`、`ost_*.yaml`、`png/`、`pcd/`、`result/`。这两份 bag 属于标定目录，建图实验回放需选择具有匹配话题的场景数据。 |
| [ws_livox/src/](ws_livox/src/) | 标定所用 ROS 包，包括 `livox_camera_calib/`、`imu_utils/`、`code_utils/`、`usb_cam/`。 |
| `r3livefyh_ws/`、`r3livefyh_ws_2/`、`r3livefyh_ws_2.1/` | 并存的 catkin 工作区快照。现场参数与代码对照可从各自 `src/r3live/` 入手。 |
| [r3livefyh_ws_2.2/](r3livefyh_ws_2.2/) | 阅读集成代码的首选，因其同时保存二维模型、参数和源码。上游准确提交及论文全部实验对应的工作区版本未锁定。 |
| [r3live_output/](r3live_output/) | 已有成果，包括 `rgb_pt.ply`、多个 PCD、`test.r3live`、`reconstructed_mesh.*`、`textured_mesh.ply` 和耗时日志。 |
| `yolo_C++/`、`yolo_C++02/`、`yolo_C++_segmentation_02/` | 独立 YOLO/OpenCV 实验，分别保存基础检测示例、检测改版和分割实验材料，含 CMake、类别表或 ONNX。 |
| [tr3d/](tr3d/) | 三维检测仓库，重点看 `configs/tr3d/`、`demo/pcd_demo.py`、`mmdet3d/apis/inference.py`、`data/s3dis/` 和 `work_dirs/`。本地 Git 基点为 `fa82f45`，归档含本地修改。 |
| `304所专利.zip` | 随项目存放的材料压缩包。 |

在 `r3livefyh_ws_2.2/src/r3live/` 下，`config/r3live_config.yaml` 是现场配置，`r3live/launch/` 是 ROS 启动入口，`r3live/src/r3live_lio.cpp`、`r3live_vio.cpp` 和 `rgb_map/` 分别对应 LIO、VIO 与彩色地图。工作区中的 `build/`、`devel/` 是历史生成目录，迁移时用本机 ROS 环境重新构建。

## 3. 上游 Git 项目与毕设实际工作

| 来源 | 如何使用 |
| --- | --- |
| [HKU MaRS · R3LIVE](https://github.com/hku-mars/r3live) / [R3LIVE++ 论文](https://doi.org/10.1109/TPAMI.2024.3456473) | 沿用 R3LIVE 系列的激光雷达–视觉–惯性紧耦合建图框架，并参考 R3LIVE++ 的光度校正与辐射重建思路。R3LIVE++ 论文指向同一个上游仓库。本地为 R3LIVE 代码快照，毕设适配了现场传感器话题、标定参数和二维推理，确切的上游版本未锁定。 |
| [SamsungLabs · TR3D](https://github.com/SamsungLabs/tr3d) | 直接借用上游三维检测实现。简化网络、TR3D 样本分配和 DIoU 是上游方法。毕设侧做了 S3DIS 与现场点云实验，归档可见对 S3DIS 配置、推理、可视化、检测头和工具脚本的本地修改。 |
| [OpenMMLab · MMDetection3D](https://github.com/open-mmlab/mmdetection3d) / [MinkowskiEngine](https://github.com/NVIDIA/MinkowskiEngine) | TR3D 的检测工程框架与稀疏卷积依赖，分别支撑模型配置、数据处理、训练与可视化，以及稀疏张量运算。 |
| [Ultralytics · YOLOv5](https://github.com/ultralytics/yolov5) / [LearnOpenCV · C++/Python 部署示例](https://github.com/spmallick/learnopencv/tree/master/Object-Detection-using-YOLOv5-and-OpenCV-DNN-in-CPP-and-Python) | YOLOv5 提供二维模型体系，LearnOpenCV 示例是 C++ 检测原型的直接来源，原型目录保留其 README 和同名源码压缩包。毕设工作包括 320×320 等输入尺寸实验、椅子模型 ONNX 部署、掩码后处理与 ROS 图像流程接入。 |
| [HKU MaRS · lidar_camera_calib](https://github.com/hku-mars/livox_camera_calib) / [imu_utils](https://github.com/gaowenliang/imu_utils) | 归档中保留的 LiDAR–相机外参标定和 IMU Allan 方差分析工具。 |
| [Livox-SDK · LIO-Livox](https://github.com/Livox-SDK/LIO-Livox) / [HKUST Aerial Robotics · VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) | 论文第 2 章使用的 LIO 与 VIO 基线，用于分析两类双传感器方案及各自局限。 |

## 4. 如何查看和复现实验

1. **先看结果。** 用点云查看工具打开 `r3live_output/rgb_pt.ply`，再看 `tr3d/demo/Area_1_conferenceRoom_1/` 的预测截图与 OBJ。
2. **回放建图与二维感知。** 在 Linux ROS 1/catkin 环境重建 `r3livefyh_ws_2.2`。修改 YAML 里的原机模型和类别表绝对路径，并确认话题与标定参数匹配。加载工作区后执行 `roslaunch r3live r3live_bag.launch`，在另一个终端运行 `rosbag play <场景数据.bag>`。归档 launch 订阅 `/laser_cloud_flat`、`/livox/imu`、`/hikrobot_camera/rgb`。若 bag 提供的话题或消息类型不同，先确认所需的驱动、预处理和重映射。
3. **单独跑 TR3D。** 从 `tr3d/` 启动，依照其 README 和 `environment.yml` 配置 Python、PyTorch/CUDA、MMDetection3D 与 MinkowskiEngine。用 `python demo/pcd_demo.py <点云> <配置.py> <权重.pth> --out-dir <输出目录>` 运行单点云推理。输入的坐标系、特征排列及存储格式须符合配置的加载器，导出的 PCD/PLY 需先按所选配置检查或转换。运行 S3DIS 训练或数据集评测前还要改配置中的原机 `data_root`。

以上为按归档入口整理的复现路径。本次整理做了源码、配置与产物的静态核对，未在 Linux/ROS/CUDA 环境重跑。

## 5. 论文报告的结果

| 任务 | 论文结果 | 适用范围 |
| --- | --- | --- |
| 彩色建图 | 空间 RMSE 3.6 cm，角度估计误差均值 0.16° | 论文第 3 章，50 m 范围内的室内实验，以人工标定平面为参考。 |
| 二维推理 | 检测 17.48 ms，实例分割 17.72 ms | 论文第 4、6 章，320×320 输入下的二维分支耗时。 |
| 综合实验 | 表 6-1 将二维、三维检测准确率均记为 96% | 对应论文的场景与统计口径。引用时保留“准确率”原称，避免与 S3DIS 标准 mAP 混用。 |
| 系统频率 | 论文第 6.4 节报告 20 Hz | 对应指定工控机与论文实验条件，当前归档尚无已核验的联合回放记录。 |

## 6. 申请仓库中的材料范围

本目录收录论文、ROS 源码与配置、标定参数及样例、二维模型与原型、TR3D 源码和部分权重，以及代表性点云和三维检测可视化。上文目录表描述原始归档。S3DIS 数据目录、训练工作目录、构建缓存与开发环境产物保存在原归档中。下列材料因体积、路径长度或访问限制留在原归档中。

- `fyh_biaoding/1.bag`
- `fyh_biaoding/2.bag`
- `fyh_biaoding/pcd/1.pcd`
- `fyh_biaoding/pcd/2.pcd`
- `r3live_output/1-1.pcd`
- `r3live_output/1-2.pcd`
- `r3live_output/1-3.pcd`
- `r3live_output/4-1.pcd`
- `r3live_output/4-2.pcd`
- `r3live_output/4-3.pcd`
- `r3live_output/4-4.pcd`
- `r3live_output/4-5.pcd`
- `r3live_output/4-6.pcd`
- `r3live_output/reconstructed_mesh.obj`
- `r3live_output/reconstructed_mesh.ply`
- `r3live_output/rgb_pt.ply`
- `r3live_output/rgb_pt（复件）.pcd`
- `r3live_output/test.r3live`
- `r3live_output/textured_mesh.ply`
- `tr3d/demo/demo/1-2/1-2_points.obj`
- `tr3d/demo/demo/1/1_points.obj`
- `tr3d/tools/work_dirs/tr3d_s3dis-3d-5class/epoch_1.pth`
- `tr3d/tools/work_dirs/tr3d_s3dis-3d-5class/epoch_12.pth`
- `tr3d/tr3d_s3dis.pth`
- `tr3d/tr3d_s3dis_self.pth`
- `tr3d/tr3d_scannet.pth`
- `ws_livox/imu_calib_data/biaoding02_2025-01-06-16-57-38.bag`
- `yolo_C++/Object-Detection-using-YOLOv5-and-OpenCV-DNN-in-CPP-and-Python.zip`
- `yolo_C++02/Object-Detection-using-YOLOv5-and-OpenCV-DNN-in-CPP-and-Python.zip`
- `yolo_C++_segmentation_02/Object-Detection-using-YOLOv5-and-OpenCV-DNN-in-CPP-and-Python.zip`
