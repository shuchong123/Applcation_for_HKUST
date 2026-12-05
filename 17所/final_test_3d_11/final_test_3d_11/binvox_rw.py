#  Copyright (C) 2012 Daniel Maturana
#  This file is part of binvox-rw-py.
#
#  binvox-rw-py is free software: you can redistribute it and/or modify
#  it under the terms of the GNU General Public License as published by
#  the Free Software Foundation, either version 3 of the License, or
#  (at your option) any later version.
#
#  binvox-rw-py is distributed in the hope that it will be useful,
#  but WITHOUT ANY WARRANTY; without even the implied warranty of
#  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#  GNU General Public License for more details.
#
#  You should have received a copy of the GNU General Public License
#  along with binvox-rw-py. If not, see <http://www.gnu.org/licenses/>.
#

# """
# Binvox to Numpy and back.
#
#
# >>> import numpy as np
# >>> import binvox_rw
# >>> with open('chair.binvox', 'rb') as f:
# ...     m1 = binvox_rw.read_as_3d_array(f)
# ...
# >>> m1.dims
# [32, 32, 32]
# >>> m1.scale
# 41.133000000000003
# >>> m1.translate
# [0.0, 0.0, 0.0]
# >>> with open('chair_out.binvox', 'wb') as f:
# ...     m1.write(f)
# ...
# >>> with open('chair_out.binvox', 'rb') as f:
# ...     m2 = binvox_rw.read_as_3d_array(f)
# ...
# >>> m1.dims==m2.dims
# True
# >>> m1.scale==m2.scale
# True
# >>> m1.translate==m2.translate
# True
# >>> np.all(m1.data==m2.data)
# True
#
# >>> with open('chair.binvox', 'rb') as f:
# ...     md = binvox_rw.read_as_3d_array(f)
# ...
# >>> with open('chair.binvox', 'rb') as f:
# ...     ms = binvox_rw.read_as_coord_array(f)
# ...
# >>> data_ds = binvox_rw.dense_to_sparse(md.data)
# >>> data_sd = binvox_rw.sparse_to_dense(ms.data, 32)
# >>> np.all(data_sd==md.data)
# True
# >>> # the ordering of elements returned by numpy.nonzero changes with axis
# >>> # ordering, so to compare for equality we first lexically sort the voxels.
# >>> np.all(ms.data[:, np.lexsort(ms.data)] == data_ds[:, np.lexsort(data_ds)])
# True

import numpy as np


class Voxels(object):
    """ Holds a binvox model.
    data is either a three-dimensional numpy boolean array (dense representation)
    or a two-dimensional numpy float array (coordinate representation).

    dims, translate and scale are the model metadata.

    dims are the voxel dimensions, e.g. [32, 32, 32] for a 32x32x32 model.

    scale and translate relate the voxels to the original model coordinates.

    To translate voxel coordinates i, j, k to original coordinates x, y, z:

    x_n = (i+.5)/dims[0]
    y_n = (j+.5)/dims[1]
    z_n = (k+.5)/dims[2]
    x = scale*x_n + translate[0]
    y = scale*y_n + translate[1]
    z = scale*z_n + translate[2]

    """

    def __init__(self, data, dims, translate, scale, axis_order):
        self.data = data
        self.dims = dims
        self.translate = translate
        self.scale = scale
        assert (axis_order in ('xzy', 'xyz'))
        self.axis_order = axis_order

    def clone(self):
        data = self.data.copy()
        dims = self.dims[:]
        translate = self.translate[:]
        return Voxels(data, dims, translate, self.scale, self.axis_order)

    def write(self, fp):
        write(self, fp)


def read_header(fp):
    """ Read binvox header. Mostly meant for internal use.
    """
    line = fp.readline().strip()
    if not line.startswith(b'#binvox'):
        raise IOError('Not a binvox file')
    dims = list(map(int, fp.readline().strip().split(b' ')[1:]))
    translate = list(map(float, fp.readline().strip().split(b' ')[1:]))
    scale = list(map(float, fp.readline().strip().split(b' ')[1:]))[0]
    line = fp.readline()
    return dims, translate, scale


def read_as_3d_array(fp, fix_coords=True):
    """ Read binary binvox format as array.

    Returns the model with accompanying metadata.

    Voxels are stored in a three-dimensional numpy array, which is simple and
    direct, but may use a lot of memory for large models. (Storage requirements
    are 8*(d^3) bytes, where d is the dimensions of the binvox model. Numpy
    boolean arrays use a byte per element).

    Doesn't do any checks on input except for the '#binvox' line.
    """
    dims, translate, scale = read_header(fp)
    raw_data = np.frombuffer(fp.read(), dtype=np.uint8)
    # if just using reshape() on the raw data:
    # indexing the array as array[i,j,k], the indices map into the
    # coords as:
    # i -> x
    # j -> z
    # k -> y
    # if fix_coords is true, then data is rearranged so that
    # mapping is
    # i -> x
    # j -> y
    # k -> z
    values, counts = raw_data[::2], raw_data[1::2]
    data = np.repeat(values, counts).astype(np.bool)
    data = data.reshape(dims)
    if fix_coords:
        # xzy to xyz TODO the right thing
        data = np.transpose(data, (0, 2, 1))
        axis_order = 'xyz'
    else:
        axis_order = 'xzy'
    return Voxels(data, dims, translate, scale, axis_order)


def read_as_coord_array(fp, fix_coords=True):
    """ Read binary binvox format as coordinates.

    Returns binvox model with voxels in a "coordinate" representation, i.e.  an
    3 x N array where N is the number of nonzero voxels. Each column
    corresponds to a nonzero voxel and the 3 rows are the (x, z, y) coordinates
    of the voxel.  (The odd ordering is due to the way binvox format lays out
    data).  Note that coordinates refer to the binvox voxels, without any
    scaling or translation.

    Use this to save memory if your model is very sparse (mostly empty).

    Doesn't do any checks on input except for the '#binvox' line.
    """
    dims, translate, scale = read_header(fp)
    raw_data = np.frombuffer(fp.read(), dtype=np.uint8)

    values, counts = raw_data[::2], raw_data[1::2]

    sz = np.prod(dims)
    index, end_index = 0, 0
    end_indices = np.cumsum(counts)
    indices = np.concatenate(([0], end_indices[:-1])).astype(end_indices.dtype)

    values = values.astype(np.bool)
    indices = indices[values]
    end_indices = end_indices[values]

    nz_voxels = []
    for index, end_index in zip(indices, end_indices):
        nz_voxels.extend(range(index, end_index))  # 放入一维的index数组
    nz_voxels = np.array(nz_voxels)
    # TODO are these dims correct?
    # according to docs,
    # index = x * wxh + z * width + y; // wxh = width * height = d * d
    # 将 index转换为x,y,z
    x = nz_voxels / (dims[0] * dims[1])
    zwpy = nz_voxels % (dims[0] * dims[1])  # z*w + y
    z = zwpy / dims[0]
    y = zwpy % dims[0]
    if fix_coords:
        data = np.vstack((x, y, z))
        axis_order = 'xyz'
    else:
        data = np.vstack((x, z, y))
        axis_order = 'xzy'

    # return Voxels(data, dims, translate, scale, axis_order)
    return Voxels(np.ascontiguousarray(data), dims, translate, scale, axis_order)

def read_as_real_coord_array(fp, res=15.0, position=np.zeros(3), fix_coords=True, use_header=False):
    """
    读取 binvox 文件为世界坐标点云（增强版）
    ------------------------------------------------------------
    ✅ 支持两种坐标恢复模式：
        - use_header=False：使用固定分辨率 res（老版本逻辑）
        - use_header=True ：根据文件头 translate/scale 自动计算
          并自动判断 scale 的方向（归一化或放大比例）
    ✅ 调试打印输出关键参数，方便验证
    ------------------------------------------------------------
    参数：
        fp : 文件句柄
        res : 每体素边长（米）
        position : 坐标中心偏移（老版本用）
        fix_coords : 是否修正坐标方向（暂保留）
        use_header : 是否使用文件头信息映射
    """
    import numpy as np
    dims, translate, scale = read_header(fp)
    raw_data = np.frombuffer(fp.read(), dtype=np.uint8)

    # ---------- 解码 RLE ----------
    values, counts = raw_data[::2], raw_data[1::2]
    end_indices = np.cumsum(counts)
    indices = np.concatenate(([0], end_indices[:-1])).astype(end_indices.dtype)
    values = values.astype(bool)
    indices = indices[values]
    end_indices = end_indices[values]

    nz_voxels = []
    for idx0, idx1 in zip(indices, end_indices):
        nz_voxels.extend(range(idx0, idx1))
    nz_voxels = np.array(nz_voxels, dtype=np.int64)

    # ---------- 计算体素索引 (i,j,k) ----------
    j = np.floor(nz_voxels / (dims[0] * dims[1])).astype(int)
    zwpy = nz_voxels % (dims[0] * dims[1])
    k = np.floor(zwpy / dims[0]).astype(int)
    i = zwpy % dims[0]

    # ---------- 坐标映射 ----------
    if use_header:
        # 自动判断 scale 方向
        if scale < 1e-2:
            inv_scale = 1.0 / scale
            print(f"[INFO] 检测到 binvox 使用归一化比例 scale={scale:.8f}，自动取倒数 {inv_scale:.2f}")
        else:
            inv_scale = scale
            print(f"[INFO] 检测到 binvox 使用放大比例 scale={scale:.2f}（直接使用）")

        x = (i + 0.5) / dims[0] * inv_scale + translate[0]
        y = (j + 0.5) / dims[1] * inv_scale + translate[1]
        z = (k + 0.5) / dims[2] * inv_scale + translate[2]
    else:
        # 兼容旧逻辑：固定分辨率 res
        scale_m = res
        x = (i - dims[0] / 2) * scale_m + position[0]
        y = (j - dims[1] / 2) * scale_m + position[1]
        z = (k - dims[2] / 2) * scale_m + position[2]
        print(f"[INFO] 使用固定分辨率 res={res:.1f}m 读取点云")

    # ---------- 输出 ----------
    data = np.vstack((x, y, z))
    print(f"[INFO] 加载体素数量: {data.shape[1]} 维度: {dims} 平移: {translate} 缩放: {scale}")
    print(f"[INFO] 坐标范围 X[{x.min():.1f}, {x.max():.1f}], Y[{y.min():.1f}, {y.max():.1f}], Z[{z.min():.1f}, {z.max():.1f}]")

    return Voxels(np.ascontiguousarray(data), dims, translate, scale, 'xyz')





# def read_as_real_coord_array(fp, res, position=np.zeros(3), fix_coords=True):
#     """
#     根据体素index获取当前的(i,j,k)索引，并转化为(x,y,z)，转换公式具体为:
#     x = (i - dims[0] / 2) * scale_m+position[0]
#     y = (j - dims[1] / 2) * scale_m+position[1]
#     z = (k - dims[2] / 2) * scale_m+position[2]
#     Parameters
#     ----------
#     fp
#     res:为实际的分辨率
#     position:栅格化时的中心位置
#     fix_coords
#
#     Returns
#     -------
#
#     """
#     dims, translate, scale = read_header(fp)
#     raw_data = np.frombuffer(fp.read(), dtype=np.uint8)
#
#     values, counts = raw_data[::2], raw_data[1::2]
#
#     sz = np.prod(dims)
#     index, end_index = 0, 0
#     end_indices = np.cumsum(counts)
#     indices = np.concatenate(([0], end_indices[:-1])).astype(end_indices.dtype)
#
#     values = values.astype(np.bool)
#     indices = indices[values]
#     end_indices = end_indices[values]
#
#     nz_voxels = []
#     for index, end_index in zip(indices, end_indices):
#         nz_voxels.extend(range(index, end_index))  # 放入一维的index数组
#     nz_voxels = np.array(nz_voxels)
#
#     scale_m = res
#
#     j = np.floor(nz_voxels / (dims[0] * dims[1])).astype(int)
#     zwpy = nz_voxels % (dims[0] * dims[1])  # z*w + y
#     k = np.floor(zwpy / dims[0]).astype(int)
#     i = zwpy % dims[0]
#
#     x = (i - dims[0] / 2) * scale_m+position[0]
#     y = (j - dims[1] / 2) * scale_m+position[1]
#     z = (k - dims[2] / 2) * scale_m+position[2]
#
#     axis_order = 'xyz'
#     data = np.vstack((x, y, z))
#
#     return Voxels(np.ascontiguousarray(data), dims, translate, scale, axis_order)


def dense_to_sparse(voxel_data, dtype=np.int):
    """ From dense representation to sparse (coordinate) representation.
    No coordinate reordering.
    """
    if voxel_data.ndim != 3:
        raise ValueError('voxel_data is wrong shape; should be 3D array.')
    return np.asarray(np.nonzero(voxel_data), dtype)


def sparse_to_dense(voxel_data, dims, dtype=np.bool):
    if voxel_data.ndim != 2 or voxel_data.shape[0] != 3:
        raise ValueError('voxel_data is wrong shape; should be 3xN array.')
    if np.isscalar(dims):
        dims = [dims] * 3
    dims = np.atleast_2d(dims).T
    # truncate to integers
    xyz = voxel_data.astype(np.int)
    # discard voxels that fall outside dims
    valid_ix = ~np.any((xyz < 0) | (xyz >= dims), 0)
    xyz = xyz[:, valid_ix]
    out = np.zeros(dims.flatten(), dtype=dtype)
    out[tuple(xyz)] = True
    return out


# def get_linear_index(x, y, z, dims):
# """ Assuming xzy order. (y increasing fastest.
# TODO ensure this is right when dims are not all same
# """
# return x*(dims[1]*dims[2]) + z*dims[1] + y

def write(voxel_model, fp):
    """ Write binary binvox format.

    Note that when saving a model in sparse (coordinate) format, it is first
    converted to dense format.

    Doesn't check if the model is 'sane'.

    """
    if voxel_model.data.ndim == 2:
        # TODO avoid conversion to dense
        dense_voxel_data = sparse_to_dense(voxel_model.data, voxel_model.dims)
    else:
        dense_voxel_data = voxel_model.data

    fp.write('#binvox 1\n')
    fp.write('dim ' + ' '.join(map(str, voxel_model.dims)) + '\n')
    fp.write('translate ' + ' '.join(map(str, voxel_model.translate)) + '\n')
    fp.write('scale ' + str(voxel_model.scale) + '\n')
    fp.write('data\n')
    if not voxel_model.axis_order in ('xzy', 'xyz'):
        raise ValueError('Unsupported voxel model axis order')

    if voxel_model.axis_order == 'xzy':
        voxels_flat = dense_voxel_data.flatten()
    elif voxel_model.axis_order == 'xyz':
        voxels_flat = np.transpose(dense_voxel_data, (0, 2, 1)).flatten()

    # keep a sort of state machine for writing run length encoding
    state = voxels_flat[0]
    ctr = 0
    for c in voxels_flat:
        if c == state:
            ctr += 1
            # if ctr hits max, dump
            if ctr == 255:
                fp.write(chr(state))
                fp.write(chr(ctr))
                ctr = 0
        else:
            # if switch state, dump
            fp.write(chr(state))
            fp.write(chr(ctr))
            state = c
            ctr = 1
    # flush out remainders
    if ctr > 0:
        fp.write(chr(state))
        fp.write(chr(ctr))


if __name__ == '__main__':
    import doctest

    doctest.testmod()
