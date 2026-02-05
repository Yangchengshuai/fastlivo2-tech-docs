# FASTLIVO2 专用图表

本目录包含 FASTLIVO2 系统的**专用技术图表**，包括核心模块关系图、序贯更新详细时序图和 ESIKF 迭代优化流程图。

## 目录

1. [四核心模块关系图](#1-四核心模块关系图)
2. [序贯更新详细时序图](#2-序贯更新详细时序图)
3. [ESIKF 迭代优化流程图](#3-esikf-迭代优化流程图)

---

## 1. 四核心模块关系图

```mermaid
graph TB
    subgraph FASTLIVO2[FASTLIVO2 系统架构]
        subgraph ESIKF[ESIKF 滤波器]
            direction TB
                x[状态向量 x<br/>19 维]
                P[协方差 P<br/>19×19]
                Fx[状态转移 Fx<br/>19×19]
                Q[过程噪声 Q<br/>19×19]
            end
        
        subgraph LIO[激光雷达模块]
            direction TB
                LIO_LIO[激光雷达-惯性里程计]
                PtPl[点面约束]
                Map[局部地图]
            end
        
        subgraph VIO[视觉模块]
            direction TB
                VIO_VIO[视觉-惯性里程计]
                PtPho[光度约束]
                RefPatch[参考图像块]
                VisMap[视觉地图点]
            end
        
        subgraph IMU[IMU 模块]
            direction TB
                IMU_Pre[IMU 预处理]
                IMU_Prop[IMU 状态传播]
                IMU_Deform[IMU 去畸变]
            end
    end
    
    x --> P
    P --> Fx
    Fx --> Q
    Q --> P
    
    Map --> PtPl
    PtPl --> LIO_LIO
    LIO_LIO --> ESIKF
    
    RefPatch --> PtPho
    PtPho --> VIO_VIO
    VIO_VIO --> ESIKF
    
    IMU_Deform --> Map
    IMU_Prop --> ESIKF
    IMU_Pre --> LIO_LIO
    
    style ESIKF fill:#e1f5fe,stroke:#333,stroke-width:3px
    style LIO fill:#f9f,stroke:#333,stroke-width:3px
    style VIO fill:#ffbb3b,stroke:#333,stroke-width:3px
    style IMU fill:#6cf,stroke:#333,stroke-width:3px
```

---

## 2. 序贯更新详细时序图

```mermaid
sequenceDiagram
    participant IMU as IMU模块
    participant LIO as 激光雷达模块
    participant VIO as 视觉模块
    participant ESIKF as ESIKF滤波器
    participant Map as 局部地图
    participant State as 状态估计
    participant Sensor as 传感器输入
    
    Note over IMU,State: 序贯更新流程：IMU 预测 → LIO 更新 → VIO 更新
    
    %% ============ 初始化阶段 ============
    Sensor->>IMU: 传感器数据输入<br/>IMU: 200-500 Hz<br/>LiDAR: ~10 Hz<br/>Camera: 20-30 Hz
    
    IMU->>State: IMU 静态初始化<br/>重力估计、偏差初始化
    
    State->>LIO: 激光雷达静态初始化<br/>第一帧初始化
    
    LIO->>Map: 查询初始重力<br/>扫描局部地图
    Map->>LIO: 返回重力方向<br/>g = -mean_acc / ||mean_acc|| · 9.81
    
    LIO->>IMU: 设置初始状态<br/>R_0 = I<br/>v_0 = 0<br/>bias_g = 0
    
    %% ============ 主循环 ============
    loop 每个时间步
        Note over IMU,ESIKF: IMU 状态传播
        IMU->>ESIKF: IMU 状态传播<br/>旋转、位置、速度<br/>协方差传播
        ESIKF->>LIO: 设置先验状态<br/>x_prior = IMU 预测
        
        Note over LIO,ESIKF: 激光雷达更新
        LIO->>Map: 点云分割 + 地图更新<br/>按相机采样时刻
        
        Note over LIO,ESIKF: 激光雷达残差构建
        LIO->>Map: 查询局部地图<br/>检索附近的体素和平面
        Map->>LIO: 返回平面参数<br/>n: 法向量<br/>d: 平面距离
        
        Note over LIO,ESIKF: 激光雷达残差构建
        LIO->>ESIKF: 构建激光雷达残差<br/>r_LIO = n·p + d<br/>H_LIO = ∂r_LIO/∂x
        
        Note over LIO,ESIKF: 激光雷达 ESIKF 更新
        LIO->>ESIKF: ESIKF 更新<br/>K_LIO = P·H_LIO^T·(H_LIO·P·H_LIO^T + R)^(-1)<br/>dx_LIO = K_LIO·r_LIO<br/>x_mid = x_prior ⊕ dx_LIO<br/>P_mid = (I - K_LIO·H_LIO)·P_prior
        
        Note over LIO,VIO: LIO 更新完成
        ESIKF->>VIO: 更新先验状态<br/>x_prior = x_mid
        
        Note over IMU,VIO: 视觉更新
        VIO->>Map: 光线投射检索<br/>网格化查询 FOV 内的视觉地图点
        Map->>VIO: 返回 VisualPoint 列表<br/>FOV 内的 VisualPoint
        
        Note over VIO,ESIKF: 视觉残差构建
        VIO->>ESIKF: 构建光度残差<br/>r_VIO = I_cur - I_ref<br/>H_VIO = ∂r_VIO/∂x
        
        Note over VIO,ESIKF: 视觉 ESIKF 更新
        VIO->>ESIKF: 视觉 ESIKF 更新<br/>K_VIO = P_mid·H_VIO^T·(H_VIO·P_mid·H_VIO^T + R)^(-1)<br/>dx_VIO = K_VIO·r_VIO<br/>x_post = x_mid ⊕ dx_VIO<br/>P_post = (I - K_VIO·H_VIO)·P_mid
        
        Note over ESIKF,Map: 后验状态发布
        ESIKF->>State: 发布后验状态<br/>x = x_post<br/>P = P_post
        ESIKF->>Map: 地图滑动窗口更新<br/>删除超出范围的体素
        
        Note over State,Sensor: 闭环反馈
        State->>Sensor: 自适应曝光时间估计<br/>更新 IMU 曝光时间参数
    end
    
    style IMU fill:#e1f5fe,stroke:#333,stroke-width:2px
    style LIO fill:#f9f,stroke:#333,stroke-width:2px
    style VIO fill:#e3f2fd,stroke:#333,stroke-width:2px
    style ESIKF fill:#ffbb3b,stroke:#333,stroke-width:2px
    style Map fill:#90ee90,stroke:#333,stroke-width:2px
    style State fill:#6cf,stroke:#333,stroke-width:2px
    style Sensor fill:#d3d2fd,stroke:#333,stroke-width:2px
```

---

## 3. ESIKF 迭代优化流程图

```mermaid
graph TB
    subgraph ESIKF_Optimization[ESIKF 迭代优化流程]
        direction TB
            subgraph Initialization[初始化]
                direction LR
                    x0[初始参数<br/>x_0 = [a, c, 0, d, e_x, e_y]]
                    epsilon[收敛阈值<br/>ε = 1e-5]
                    max_iter[最大迭代次数<br/>N = 5]
                    W[权重矩阵<br/>Huber 损失权重]
                end
            
            subgraph Iteration[迭代循环]
                direction TB
                    k[迭代计数<br/>k = 0, 1, ..., N-1]
                    
                    subgraph Residual[残差计算]
                        direction TB
                            RefI[参考图像块<br/>I_ref(u, v)<br/>8×8 = 64 像素]
                            CurI[当前图像块<br/>I_cur(A·(u, v)+b)<br/>双线性插值]
                            r[残差向量<br/>r = [r_1, r_2, ..., r_64]]
                        end
                    
                    subgraph Jacobian[雅可比计算]
                        direction TB
                            GradI[参考梯度<br/>[∇I_ref_u; ∇I_ref_v]]
                            GradCur[当前梯度<br/>[∇I_cur_u; ∇I_cur_v]]
                            J[雅可比矩阵<br/>∂r/∂x<br/>64×6 维]
                        end
                    
                    subgraph Update[参数更新]
                        direction TB
                            H_Gauss[高斯-牛顿 Hessian<br/>H = J^T · W · J]
                            b[残差向量<br/>b = J^T · W · r]
                            dx[更新量<br/>dx = -H^(-1) · b]
                            x_next[新参数<br/>x_{k+1} = x_k + dx]
                        end
                    
                    subgraph Convergence[收敛检查]
                        direction TB
                            Norm[范数<br/>||dx||]
                            Check[条件<br/>||dx|| < ε]
                            Break[提前终止<br/>if (检查) break]
                        end
                end
            
            subgraph Output[输出]
                direction TB
                    Optimal[最优参数<br/>x* = x_next<br/>A* = [a*, c*; 0, d*]]
                    Warp[仿射变换<br/>Warp(A*, b*)]
                end
    end
    
    x0 --> Iteration
    epsilon --> Iteration
    max_iter --> Iteration
    
    Iteration --> Residual
    RefI --> Residual
    CurI --> Residual
    Residual --> J
    
    J --> Update
    
    Update --> Convergence
    
    Convergence --> Optimal
    
    style Initialization fill:#e1f5fe,stroke:#333,stroke-width:2px
    style Iteration fill:#bbdefb,stroke:#333,stroke-width:2px
    style Convergence fill:#f9f,stroke:#333,stroke-width:2px
    style Output fill:#90ee90,stroke:#333,stroke-width:2px
```

---

## 图表说明

### 关键参数

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| 收敛阈值 ε | 1e-5 | 1e-6-1e-3 | 停止迭代条件 |
| 最大迭代次数 N | 5 | 3-10 | 迭代上限 |
| 图像块大小 | 8×8 | 4×4-16×16 | 仿射变换窗口 |
| 金字塔层级 | 4 | 2-6 | 图像金字塔层数 |

### 状态转移方程

**高斯-牛顿迭代**：
```
x_{k+1} = x_k + dx_k
dx_k = -H_k^(-1) · ∇f(x_k)
H_k = J^T · W · J
```

其中：
- `x_k`: 第 k 次迭代的参数向量
- `dx_k`: 参数更新量
- `J`: 雅可比矩阵
- `W`: 权重矩阵（Huber 损失）
- `∇f(x_k)`: 目标函数梯度

---

## 代码位置映射

| 功能 | 文件 | 函数/类 | 说明 |
|------|------|----------|------|
| 四大模块关系 | `include/common_lib.h` | StatesGroup | 状态向量定义 |
| 序贯更新 | `src/LIVMapper.cpp` | `stateEstimationAndMapping()` | 主处理函数 |
| ESIKF 迭代 | `src/voxel_map.cpp` | `ESIKF` 类 | 滤波器实现 |
| 视觉优化 | `src/vio.cpp` | VIOManager | 视觉管理器 |

---

## 技术要点

### 序贯更新优势

**优势 1：计算效率**
- LIO 和 VIO 分步执行，避免联合优化的计算复杂度
- 每个模块可以使用不同的优化策略

**优势 2：鲁棒性**
- 激光雷达失效时，VIO 可以独立工作
- 视觉约束失效时，LIO 可以独立工作

**优势 3：调试友好**
- 可以独立调试每个模块
- 便于性能分析和优化

### ESIKF 迭代优化

**高斯-牛顿法优势**
- 二阶收敛（比梯度下降快）
- 不需要精确计算 Hessian 矩阵
- 权重可以灵活设置

**收敛判断**
- 当参数更新量小于阈值时停止
- 避免过拟合
- 保证数值稳定性

---

## 文件关联

**相关文档章节**：
- 第 2 章：FASTLIVO2 系统概述
- 第 6 章：序贯更新流程
- 第 13 章：激光雷达测量模型
- 第 14 章：视觉测量模型--视觉地图点的选择

**相关代码文件**：
- `include/common_lib.h` - StatesGroup 结构
- `src/LIVMapper.cpp` - 主处理流程
- `src/voxel_map.cpp` - ESIKF 滤波器
- `src/vio.cpp` - 视觉管理器

---

**文档维护信息**：
- 版本：v1.0
- 创建时间：2025-06-17
- 维护者：Clive (AI 技术助手)
