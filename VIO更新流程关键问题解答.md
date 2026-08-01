# VIO更新流程关键问题解答

> **代码校准（2026-08-01）**：本问答的四个核心结论与 `main@0d2c034` 基本一致：逆组合按需预计算、网格均匀选点、按位姿/像素变化增加 Feature、法向量在主线程同步更新。代码块中的 `ikinghandbot/...` 是历史路径前缀，行号可能漂移；以当前仓库符号为准。详见 [`00-代码基线审查报告.md`](00-代码基线审查报告.md)。

## 问题1：预计算参考图像块（按需）的作用

### 1.1 预计算的内容

**计算参考图像块的梯度和雅可比**：

```1328:1397:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
void VIOManager::precomputeReferencePatches(int level)
{
  for (int i = 0; i < total_points; i++)
  {
    VisualPoint *pt = visual_submap->voxel_points[i];
    cv::Mat img = pt->ref_patch->img_;
    
    // 1. 计算参考图像块的梯度（du, dv）
    float du = 0.5f * ((w_ref_tl * img_ptr[scale] + ...) - (w_ref_tl * img_ptr[-scale] + ...));
    float dv = 0.5f * ((w_ref_tl * img_ptr[scale * width] + ...) - (w_ref_tl * img_ptr[-scale * width] + ...));
    
    Jimg << du, dv;
    Jimg = Jimg * (1.0 / scale);
    
    // 2. 计算投影雅可比 Jdpi
    computeProjectionJacobian(pf, Jdpi);
    
    // 3. 计算相对于参考帧状态的雅可比
    JdR = Jimg * Jdpi * R_ref_w * p_w_hat;  // 相对于旋转的雅可比
    Jdt = -Jimg * Jdpi * R_ref_w;            // 相对于平移的雅可比
    
    // 4. 保存到 H_sub_inv
    H_sub_inv.block<1, 6>(i * patch_size_total + x * patch_size + y, 0) << JdR, Jdt;
  }
  
  has_ref_patch_cache = true;
}
```

### 1.2 为什么需要预计算？

**关键理解**：在逆组合方法（Inverse Compositional）中，参考图像块的雅可比矩阵**只依赖于参考帧的状态**，不依赖于当前状态。

**标准方法 vs 逆组合方法**：

| 方法 | 每次迭代的计算 | 效率 |
|------|--------------|------|
| **标准方法**（`updateState`） | 重新计算当前图像块梯度 + 重新计算雅可比 | 较慢 |
| **逆组合方法**（`updateStateInverse`） | 使用预计算的雅可比，只需矩阵变换 | 较快 |

**逆组合方法中的使用**：

```1471:1475:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
// 从预计算的H_sub_inv中读取
MD(1, 3) J_dR = H_sub_inv.block<1, 3>(i * patch_size_total + x * patch_size + y, 0);
MD(1, 3) J_dt = H_sub_inv.block<1, 3>(i * patch_size_total + x * patch_size + y, 3);

// 根据当前状态变换预计算的雅可比（只需矩阵乘法，不需要重新计算梯度）
JdR = J_dR * Rwi + J_dt * P_wi_hat * Rwi;
Jdt = J_dt * Rwi;
```

### 1.3 为什么是"按需"的？

**按需的原因**：

1. **仅在逆组合方法中需要**：
   - 如果`inverse_composition_en = false`，使用标准方法，不需要预计算
   - 如果`inverse_composition_en = true`，使用逆组合方法，需要预计算

2. **只在第一次迭代时计算**：
   ```1426:1426:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
   if (has_ref_patch_cache == false) precomputeReferencePatches(level);
   ```
   - 第一次迭代时，`has_ref_patch_cache = false`，触发预计算
   - 预计算后，`has_ref_patch_cache = true`，后续迭代直接使用

3. **每个金字塔层级独立**：
   - 不同金字塔层级需要不同的预计算
   - 每个层级在第一次迭代时按需计算

**优势**：
- **减少计算量**：参考图像块的梯度只需计算一次
- **提高效率**：后续迭代只需简单的矩阵变换（O(1)），而不是重新计算梯度（O(patch_size²)）
- **灵活性**：标准方法不需要预计算，保持代码简洁

---

## 问题2：生成新的视觉地图点中的"网格"机制

### 2.1 网格的作用

**图像网格划分**：

```67:78:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
if (grid_size > 10)
{
  grid_n_width = ceil(static_cast<double>(width / grid_size));
  grid_n_height = ceil(static_cast<double>(height / grid_size));
}
else
{
  grid_size = static_cast<int>(height / grid_n_height);
  grid_n_height = ceil(static_cast<double>(height / grid_size));
  grid_n_width = ceil(static_cast<double>(width / grid_size));
}
length = grid_n_width * grid_n_height;
```

**网格的作用**：**保证特征点在图像上均匀分布**

### 2.2 网格筛选机制

**Step 1: 点云投影到图像网格**：

```810:833:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
for (int i = 0; i < pg.size(); i++)
{
  if (pg[i].normal == V3D(0, 0, 0)) continue;
  
  V3D pt = pg[i].point_w;
  V2D pc(new_frame_->w2c(pt));  // 投影到图像坐标
  
  if (new_frame_->cam_->isInFrame(pc.cast<int>(), border))
  {
    // 计算点属于哪个网格
    int index = static_cast<int>(pc[1] / grid_size) * grid_n_width + static_cast<int>(pc[0] / grid_size);
    
    // 如果这个网格还没有视觉地图点（TYPE_MAP）
    if (grid_num[index] != TYPE_MAP)
    {
      // 计算特征响应（Shi-Tomasi角点检测）
      float cur_value = vk::shiTomasiScore(img, pc[0], pc[1]);
      
      // 选择响应最大的点
      if (cur_value > scan_value[index])
      {
        scan_value[index] = cur_value;
        append_voxel_points[index] = pg[i];
        grid_num[index] = TYPE_POINTCLOUD;
      }
    }
  }
}
```

**Step 2: 从每个网格中选择最佳点创建VisualPoint**：

```861:899:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
for (int i = 0; i < length; i++)
{
  if (grid_num[i] == TYPE_POINTCLOUD)  // 这个网格有候选点
  {
    pointWithVar pt_var = append_voxel_points[i];  // 获取该网格中响应最大的点
    
    // 视角检查
    V3D norm_vec(new_frame_->T_f_w_.rotation_matrix() * pt_var.normal);
    V3D dir(new_frame_->T_f_w_ * pt);
    dir.normalize();
    double cos_theta = dir.dot(norm_vec);
    
    // 提取图像块
    float *patch = new float[patch_size_total];
    getImagePatch(img, pc, patch, 0);
    
    // 创建新的VisualPoint
    VisualPoint *pt_new = new VisualPoint(pt);
    Feature *ftr_new = new Feature(pt_new, patch, pc, f, new_frame_->T_f_w_, 0);
    pt_new->addFrameRef(ftr_new);
    
    // 设置法向量和协方差
    pt_new->normal_ = pt_var.normal;
    pt_new->covariance_ = pt_var.var;
    
    insertPointIntoVoxelMap(pt_new);
  }
}
```

### 2.3 为什么要用网格？

**原因**：

1. **均匀分布**：确保特征点在图像上均匀分布，避免特征点聚集在某个区域
2. **特征质量**：每个网格选择响应最大的点，保证特征质量
3. **计算效率**：网格划分后，只需比较同一网格内的点，减少比较次数
4. **避免重复**：每个网格最多创建一个视觉地图点，避免重复

**网格状态**：
- `TYPE_UNKNOWN`：未知，没有点
- `TYPE_MAP`：已有视觉地图点（从视觉稀疏地图检索到的）
- `TYPE_POINTCLOUD`：有候选点（从点云投影的）

**筛选逻辑**：
- 如果网格已有视觉地图点（`TYPE_MAP`），不再添加新点
- 如果网格没有视觉地图点，从投影到该网格的点中选择响应最大的

---

## 问题3：更新视觉地图点中的"添加新的观测特征"

### 3.1 添加新的观测特征的含义

**是的，就是添加新的图像块**：

```955:965:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
if (add_flag)
{
  update_num += 1;
  update_flag[i] = 1;
  
  // 提取当前图像块
  float *patch_temp = new float[patch_size_total];
  getImagePatch(img, pc, patch_temp, 0);
  
  // 创建新的Feature对象（包含图像块）
  Vector3d f = cam->cam2world(pc);
  Feature *ftr_new = new Feature(pt, patch_temp, pc, f, new_frame_->T_f_w_, visual_submap->search_levels[i]);
  ftr_new->img_ = img;
  ftr_new->id_ = new_frame_->id_;
  ftr_new->inv_expo_time_ = state->inv_expo_time;
  
  // 添加到观测列表
  pt->addFrameRef(ftr_new);
}
```

**Feature对象包含**：
- `patch_`：图像块数据（8×8像素）
- `px_`：像素坐标
- `f_`：归一化方向向量
- `T_f_w_`：帧的位姿
- `img_`：原始图像
- `id_`：帧ID
- `inv_expo_time_`：曝光时间

### 3.2 判断条件的含义

**是的，判断条件用来决定什么时候需要更新视觉地图点（添加新的观测）**：

```932:945:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
bool add_flag = false;

// Step 1: 时间间隔（注释掉的代码）
// if(new_frame_->id_ >= last_feature->id_ + 10) add_flag = true;

// Step 2: 位姿变化
SE3 pose_ref = last_feature->T_f_w_;
SE3 pose_cur = new_frame_->T_f_w_;
SE3 delta_pose = pose_ref * pose_cur.inverse();
double delta_p = delta_pose.translation().norm();
double delta_theta = ...;
if (delta_p > 0.5 || delta_theta > 0.3) add_flag = true;  // 平移>0.5m 或 旋转>0.3rad

// Step 3: 像素距离
Vector2d last_px = last_feature->px_;
double pixel_dist = (pc - last_px).norm();
if (pixel_dist > 40) add_flag = true;  // 像素距离>40像素
```

**判断逻辑**：
- **位姿变化大**：相机移动或旋转较大，需要新的观测来跟踪
- **像素距离大**：点在图像上的位置变化大，需要新的图像块
- **时间间隔**：距离上次观测时间过长（代码中注释掉，但逻辑存在）

**为什么需要这些判断**：
1. **避免冗余**：如果位姿和像素位置变化很小，不需要添加新观测
2. **保证质量**：只在有足够变化时才添加，确保观测的有效性
3. **控制数量**：维护观测特征数量上限（最多30个），避免内存无限增长

---

## 问题4：更新法向量的表述

### 4.1 实际代码中的法向量更新

**updateReferencePatch中的法向量更新**：

```998:1032:ikinghandbot/src/FAST-LIVO2/src/vio.cpp
VoxelPlane &plane = *current_octo->plane_ptr_;

// 计算点到平面的距离
float dis_to_plane = plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_;
float dis_to_plane_abs = fabs(dis_to_plane);

// 马氏距离检验
Eigen::Matrix<double, 1, 6> J_nq;
J_nq.block<1, 3>(0, 0) = p_w - plane.center_;
J_nq.block<1, 3>(0, 3) = -plane.normal_;
double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
sigma_l += plane.normal_.transpose() * pt->covariance_ * plane.normal_;

if (dis_to_plane_abs < 3 * sqrt(sigma_l))
{
  // 更新法向量（基于平面法向量）
  if (pt->previous_normal_.dot(plane.normal_) < 0) 
    pt->normal_ = -plane.normal_;
  else 
    pt->normal_ = plane.normal_;
  
  // 判断收敛
  double normal_update = (pt->normal_ - pt->previous_normal_).norm();
  if (normal_update < 0.0001 && pt->obs_.size() > 10)
  {
    pt->is_converged_ = true;
  }
}
```

### 4.2 关于"独立线程优化"的说明

**代码检查结果**：
- **没有找到独立的法向量优化线程**
- `updateReferencePatch`是在主线程中**同步执行**的
- 只有OpenMP并行计算（用于计算雅可比矩阵）

**实际实现**：
- 法向量更新是基于**体素地图的平面法向量先验**
- 在主线程中同步更新，不是独立线程
- 法向量优化（基于光度误差的优化）可能在其他地方，但不在`updateReferencePatch`中

**正确的表述**：
- ✅ **"更新法向量（基于平面法向量先验）"**
- ❌ **"更新法向量（基于平面法向量先验、独立线程优化）"** - 不准确

**如果存在独立线程优化**（可能在文档中描述但代码中未实现）：
- 应该是基于光度误差的法向量优化
- 在后台线程中异步执行
- 但在当前代码的`updateReferencePatch`中，法向量更新是同步的，基于体素地图的平面信息

---

## 总结

### 问题1：预计算参考图像块
- **作用**：预计算参考图像块的梯度和雅可比，避免每次迭代重新计算
- **为什么按需**：仅在逆组合方法中需要，且只在第一次迭代时计算

### 问题2：网格机制
- **作用**：保证特征点在图像上均匀分布
- **筛选**：每个网格选择响应最大的点，创建VisualPoint

### 问题3：添加新的观测特征
- **含义**：添加新的Feature对象（包含图像块）
- **判断条件**：位姿变化、像素距离等，用来决定是否需要添加新观测

### 问题4：法向量更新
- **实际实现**：基于体素地图的平面法向量先验，在主线程中同步更新
- **独立线程优化**：在当前代码的`updateReferencePatch`中不存在

---

**文档生成时间**：2024年
**状态**：已校准
