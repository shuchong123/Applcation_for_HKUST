# import airsim
# import os
#
# # 更新地图之后，打开新的地图关卡，用于生成体素地图，并将其命名，在这里center被设置为player_start
# c = airsim.VehicleClient()
# center = airsim.Vector3r(0, 0, 0)
#
# # # # 分辨率设置，目前丛林为15m,强连通性山地为15m，城市为15m,弱连通性山地为15m
# # -------- 输入坐标为为若x为8000，y为8000，z为2000，则以player_start为原点的x:(-4000,4000),y:(-4000,4000),z:(-1000,1000)范围的地图将被体素化 --------#
# ###---------必须在三个坐标范围全部相等的情况下binvox里的坐标才是相对坐标
#
# # output_path = os.path.join(os.getcwd(), "jungle.binvox")
# # done = c.simCreateVoxelGrid(center, 8000, 8000, 8000, 15, output_path)
#
# output_path = os.path.join(os.getcwd(), "Dense_hill.binvox")
# done = c.simCreateVoxelGrid(center, 15000, 15000, 15000, 15, output_path)
#
# # output_path = os.path.join(os.getcwd(), "Dense_hill.binvox")
# # done = c.simCreateVoxelGrid(center, 7995, 7995, 7995, 15, output_path)
#
# print(done)




##根据binvox体素地图和输入的切割高度z_threshold得到二维栅格地图sorted_filtered_data
import binvox_rw
import numpy as np
import matplotlib.pyplot as plt

# 打开所构建的栅格化地图，将其转换成真实坐标
with open('Dense_hill.binvox', 'rb') as f:
     model = binvox_rw.read_as_real_coord_array(fp=f, res=15, position=np.zeros(3), fix_coords=True)

print(model.dims)  # 输出：[32, 32, 32]
print(model.scale)  # 输出：41.133000000000003
print(model.translate)  # 输出：[0.0, 0.0, 0.0]
print(model.data) #####
print(min(model.data[2]))
print(max(model.data[2]))
# #
true_height = 300 #实际切割高度（单位m，为什么这里为的数据为绝对坐标而不是相对player_start的相对坐标？）丛林25，城市50，山地300
mask = model.data[2, :] >= true_height
# #
# # 应用过滤条件到整个数据集
filtered_data = np.vstack([model.data[0, mask], model.data[1, mask], model.data[2, mask]])
print(filtered_data)
print(min(filtered_data[2]))
sorted_indices = np.argsort(filtered_data[2, :])
#
# # 使用排序索引来重新排列filtered_data
sorted_filtered_data = filtered_data[:, sorted_indices]
print(sorted_filtered_data)

points = np.array(sorted_filtered_data)
y = points[0]
x = points[1]
z = points[2]

# 创建3D图
fig = plt.figure(figsize=(8, 6))
ax = fig.add_subplot(111, projection='3d')

ax.scatter(x, y, z, c='b', marker='o', s=20)


scale = 1  # z 轴缩小 10 倍

x_range = np.ptp(x)
y_range = np.ptp(y)
z_range = np.ptp(z)
ax.set_box_aspect([x_range, y_range, z_range * scale])

ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')

# 调整视角
ax.view_init(elev=20, azim=45)

plt.title("3D Map")
plt.show()