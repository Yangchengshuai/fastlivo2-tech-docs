# 重匹配机制（rematch_num）详解

> **代码校准（2026-08-01）**：`rematch_num` 不控制重新匹配这一点正确，但它也不是“连续两次稳定确认”。计数可由不连续的收敛轮累计，第一次还可能来自倒数第二轮的未收敛兜底；最后一轮无论是否收敛都会更新协方差并退出。精确状态机见 [`00-代码基线审查报告.md`](00-代码基线审查报告.md)。

## 1. 核心理解

**重要澄清**：`rematch_num` 并不是"重匹配"的标志，而是一个**协方差更新条件计数器**。它的作用是确保协方差更新在状态稳定后进行。

---

## 2. 代码逻辑分析

### 2.1 关键代码片段

```371:500:ikinghandbot/src/FAST-LIVO2/src/voxel_map.cpp
bool flg_EKF_inited, flg_EKF_converged, EKF_stop_flg = 0;
int rematch_num = 0;

for (int iterCount = 0; iterCount < config_setting_.max_iterations_; iterCount++)
{
    // 每次迭代都会重新匹配（因为状态在更新）
    BuildResidualListOMP(pv_list_, ptpl_list_);
    
    // ... ESIKF更新
    state_ += solution;
    
    // 收敛判断
    if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) 
    { 
      flg_EKF_converged = true; 
    }
    
    /*** Rematch Judgement ***/
    // 关键：rematch_num的递增条件
    if (flg_EKF_converged || ((rematch_num == 0) && (iterCount == (config_setting_.max_iterations_ - 2)))) 
    { 
      rematch_num++; 
    }
    
    /*** Convergence Judgements and Covariance Update ***/
    // 协方差更新的条件
    if (!EKF_stop_flg && (rematch_num >= 2 || (iterCount == config_setting_.max_iterations_ - 1)))
    {
      /*** Covariance Update ***/
      state_.cov.block<DIM_STATE, DIM_STATE>(0, 0) =
          (I_STATE.block<DIM_STATE, DIM_STATE>(0, 0) - G.block<DIM_STATE, DIM_STATE>(0, 0)) * 
          state_.cov.block<DIM_STATE, DIM_STATE>(0, 0);
      EKF_stop_flg = true;
    }
    if (EKF_stop_flg) break;
}
```

### 2.2 逻辑流程

```
初始化: rematch_num = 0

for 每次迭代:
    ├─ 重新匹配点云到平面（BuildResidualListOMP）
    ├─ ESIKF更新状态
    ├─ 判断是否收敛
    │
    ├─ rematch_num递增条件：
    │   ├─ 情况1: 收敛了 → rematch_num++
    │   └─ 情况2: 未收敛 && rematch_num==0 && 倒数第二次迭代 → rematch_num++
    │
    └─ 协方差更新条件：
        ├─ 情况1: rematch_num >= 2 → 更新协方差并停止
        └─ 情况2: 最后一次迭代 → 强制更新协方差并停止
```

---

## 3. rematch_num的真正作用

### 3.1 不是"重匹配"标志

**误解**：`rematch_num` 表示重新匹配的次数。

**真相**：
- 每次迭代都会调用 `BuildResidualListOMP`，都会重新匹配
- `rematch_num` 只是记录"满足协方差更新条件"的次数
- 它是一个**协方差更新的安全机制**

### 3.2 双重确认机制

**为什么需要 `rematch_num >= 2`？**

1. **第一次触发**（`rematch_num = 1`）：
   - 可能是收敛了，但状态可能还不够稳定
   - 或者是在倒数第二次迭代时触发（未收敛的情况）
   - **此时不更新协方差**，继续迭代

2. **第二次触发**（`rematch_num = 2`）：
   - 如果第一次是收敛触发的，第二次再次收敛说明状态稳定
   - 如果第一次是倒数第二次迭代触发的，第二次可能是收敛了
   - **此时更新协方差**，确保在状态稳定后才更新

**目的**：避免在状态不稳定时更新协方差，导致后续迭代不稳定。

---

## 4. 各种情况的处理

### 4.1 情况1：正常收敛（理想情况）

```
迭代0: rematch_num=0, 未收敛
迭代1: rematch_num=0, 未收敛
迭代2: rematch_num=0, 未收敛
迭代3: rematch_num=1, 收敛了！ → rematch_num++
迭代4: rematch_num=2, 又收敛了！ → rematch_num++
       → 满足 rematch_num >= 2
       → 更新协方差，停止迭代
```

**说明**：两次收敛确认状态稳定，安全更新协方差。

### 4.2 情况2：倒数第二次迭代触发（未收敛）

```
迭代0: rematch_num=0, 未收敛
迭代1: rematch_num=0, 未收敛
迭代2: rematch_num=0, 未收敛
迭代3: rematch_num=1, 未收敛，但是倒数第二次迭代 → rematch_num++
迭代4: rematch_num=2, 最后一次迭代
       → 满足 rematch_num >= 2
       → 更新协方差，停止迭代
```

**说明**：即使未收敛，也会在倒数第二次迭代时触发第一次，最后一次迭代时满足条件。

### 4.3 情况3：一直不收敛（最坏情况）

```
迭代0: rematch_num=0, 未收敛
迭代1: rematch_num=0, 未收敛
迭代2: rematch_num=0, 未收敛
迭代3: rematch_num=1, 未收敛，但是倒数第二次迭代 → rematch_num++
迭代4: rematch_num=1, 未收敛，最后一次迭代
       → 不满足 rematch_num >= 2
       → 但是满足 iterCount == max_iterations_ - 1
       → 强制更新协方差，停止迭代
```

**说明**：即使一直不收敛，也会在最后一次迭代时强制更新协方差并停止，避免无限迭代。

---

## 5. 为什么需要这个机制？

### 5.1 协方差更新的重要性

协方差更新是ESIKF的关键步骤：
```cpp
P_new = (I - K · H) · P_old
```

如果状态不稳定时更新协方差：
- 可能导致协方差估计不准确
- 影响后续迭代的收敛性
- 可能导致系统不稳定

### 5.2 双重确认的好处

1. **提高稳定性**：确保在状态稳定后才更新协方差
2. **避免过早停止**：第一次触发时不立即停止，给系统更多机会收敛
3. **处理边界情况**：即使不收敛，也能在最后一次迭代时安全退出

---

## 6. 与"重匹配"的关系

### 6.1 真正的重匹配

**每次迭代都会重匹配**：
- 每次迭代都调用 `BuildResidualListOMP`
- 因为状态在更新，点云位置在变化
- 需要重新查询体素地图，找到新的最近平面

**这不是 `rematch_num` 控制的**，而是迭代优化的自然结果。

### 6.2 rematch_num的作用

`rematch_num` 只是：
- 记录"满足协方差更新条件"的次数
- 确保协方差更新在状态稳定后进行
- 与"重匹配"没有直接关系

---

## 7. 总结

### 7.1 核心要点

1. **`rematch_num` 不是重匹配标志**，而是协方差更新的安全机制
2. **每次迭代都会重匹配**，这是迭代优化的自然结果
3. **`rematch_num >= 2`** 是双重确认机制，确保状态稳定后才更新协方差
4. **最后一次迭代强制更新**，处理一直不收敛的情况

### 7.2 设计意图

这个机制的设计意图是：
- **稳定性优先**：确保协方差更新在状态稳定后进行
- **鲁棒性**：处理各种边界情况（收敛、不收敛、部分收敛）
- **安全性**：避免过早更新协方差导致系统不稳定

### 7.3 命名问题

**建议**：`rematch_num` 的命名容易引起误解，更好的命名可能是：
- `cov_update_ready_count`（协方差更新就绪计数）
- `stability_check_count`（稳定性检查计数）
- `convergence_confirm_count`（收敛确认计数）

但为了保持与原始代码一致，我们仍然使用 `rematch_num` 这个名称。

---

**生成时间**：2024年
**文档状态**：已校准
