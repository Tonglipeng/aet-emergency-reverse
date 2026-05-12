# AET 自动紧急倒车系统 - 车规级架构设计文档

**文档版本**: V1.0  
**编制日期**: 2026-05-12  
**文档密级**: 内部公开  

---

## 一、系统概述

### 1.1 项目定位

AET (Automatic Emergency Transfer) 自动紧急倒车系统是一套**车规级量产**主动安全系统，在突发危险情况下（前进方向无法避让、两侧无安全空间），通过自动执行紧急倒车操作快速脱离危险区域。

### 1.2 目标平台

| 平台 | SoC | 算力 | 功能安全 | 适用场景 |
|------|-----|------|----------|----------|
| **NVIDIA Orin-X** | DRIVE Orin | 254 TOPS | ASIL-D | 高端车型（蔚来、理想、小鹏） |
| **Horizon J5** | Journey 5 | 128 TOPS | ASIL-B/B+ | 中端车型（理想、比亚迪） |
| **Qualcomm SA8775P** | Snapdragon Ride Flex | 60 TOPS | ASIL-D | 舱驾一体方案（极狐、零跑） |

---

## 二、系统架构设计

### 2.1 分层架构

```
┌─────────────────────────────────────────────────────────────┐
│ 应用层 (Application Layer)                                   │
│  • AET决策控制器      • 轨迹规划器(MPC)    • 风险评估模块    │
├─────────────────────────────────────────────────────────────┤
│ 中间件层 (Middleware Layer)                                  │
│  • ROS2/DDS (进程间通信)  • AUTOSAR Adaptive (服务化架构)    │
│  • SOME/IP (车载网络通信) • CyberRT (Apollo中间件)           │
├─────────────────────────────────────────────────────────────┤
│ 框架层 (Framework Layer)                                     │
│  NVIDIA: DriveWorks 5 + CUDA + TensorRT                     │
│  Horizon: 天工开物 + BPU SDK + AIDI                         │
│  Qualcomm: Snapdragon Ride + SNPE + Hexagon DSP             │
├─────────────────────────────────────────────────────────────┤
│ 操作系统层 (OS Layer)                                        │
│  • QNX 7.1 (ASIL-D认证)  • Linux (RT-PREEMPT实时补丁)       │
│  • AUTOSAR Classic (CAN/Ethernet通信)                        │
├─────────────────────────────────────────────────────────────┤
│ 硬件层 (Hardware Layer)                                      │
│  • NVIDIA Orin-X / Horizon J5 / Qualcomm SA8775P            │
│  • 传感器: 8摄像头 + 1激光雷达 + 5毫米波雷达 + 12超声波      │
└─────────────────────────────────────────────────────────────┘
```

### 2.2 多平台适配策略

采用**硬件抽象层(HAL)**设计，实现一套算法代码，多平台部署：

```
aet_core/                     # 平台无关核心算法
├── perception/               # 感知融合
├── planning/                 # 轨迹规划
├── decision/                 # 决策控制
└── control/                  # 车辆控制

hal/                          # 硬件抽象层
├── hal_nvidia_orin/          # NVIDIA平台实现
│   ├── cuda_kernels/         # CUDA加速内核
│   ├── tensorrt_models/      # TensorRT推理引擎
│   └── driveworks_wrapper/   # DriveWorks封装
├── hal_horizon_j5/           # 地平线平台实现
│   ├── bpu_models/           # BPU模型
│   ├── aidi_runtime/         # AIDI运行时
│   └── taige_middleware/     # 踏歌中间件封装
└── hal_qualcomm_sa8775p/     # 高通平台实现
    ├── snpe_models/          # SNPE模型
    ├── hexagon_dsp/          # Hexagon DSP代码
    └── ride_sdk_wrapper/     # Ride SDK封装
```

---

## 三、感知融合架构

### 3.1 传感器配置

| 传感器 | 数量 | 型号 | 探测范围 | 用途 |
|--------|------|------|----------|------|
| **摄像头** | 8个 | 安森美AR0820AT (800万像素) | 0.5-200m | 目标检测、车道线、语义分割 |
| **激光雷达** | 1个 | 禾赛AT128 (128线) | 0.1-200m | 3D点云、精确距离测量 |
| **毫米波雷达** | 5个 | 大陆ARS548 (4D成像) | 0.2-300m | 速度测量、恶劣天气感知 |
| **超声波雷达** | 12个 | 博世UPA | 0.2-5m | 近距离障碍物检测 |

### 3.2 BEV + Transformer 融合架构

```
摄像头图像 ──┐
             ↓
          ResNet-50 Backbone
             ↓
          BEV Pooling (LSS)
             ↓
激光雷达点云 ─→ Transformer Encoder ─→ 3D Occupancy Grid
             ↑                         ↓
毫米波雷达 ──┘                      目标列表
                                  (位置、速度、类别)
```

### 3.3 多传感器时间同步

- **硬件同步**: PTP (Precision Time Protocol)，精度 < 1μs
- **软件同步**: ROS2 message_filters，时间戳对齐
- **外参标定**: 出厂标定 + 在线自标定

---

## 四、决策与规划算法

### 4.1 AET触发条件（6项判定）

```cpp
bool AETDecisionController::should_trigger(const PerceptionData& data) {
    // 条件1: 前方碰撞风险
    float ttc_front = calculate_TTC(data.front_obstacle);
    if (ttc_front >= 1.5f) return false;
    
    // 条件2: AEB无法避免碰撞
    float stopping_distance = calc_stopping_distance(current_speed);
    if (stopping_distance < data.front_distance) return false;
    
    // 条件3: 两侧无避让空间
    if (data.left_clearance > 2.5f || data.right_clearance > 2.5f) {
        return false;  // 可以侧向避让
    }
    
    // 条件4: 后方有足够倒车空间
    if (data.rear_clearance < 5.0f) return false;
    
    // 条件5: 后方无快速接近车辆
    float ttc_rear = calculate_TTC(data.rear_vehicle);
    if (ttc_rear < 3.0f) return false;
    
    // 条件6: 车速在AET工作范围内
    if (current_speed > 30.0f) return false;  // km/h
    
    return true;  // 所有条件满足，触发AET
}
```

### 4.2 MPC轨迹规划

```cpp
class MPTrajectoryPlanner {
public:
    Trajectory plan_reverse_trajectory(
        const VehicleState& current_state,
        const ObstacleList& obstacles,
        float target_reverse_distance
    );
    
private:
    // 目标函数
    // J = Σ [w1*(x-x_ref)² + w2*(y-y_ref)² + w3*(v-v_ref)² 
    //       + w4*δ² + w5*a²]
    
    // 约束条件
    // - 最大横向加速度: 0.3g
    // - 最大转向角: ±35°
    // - 轮胎附着极限: μ*g
    // - 避障安全距离: 0.5m
    
    // 使用OSQP或IPOPT求解
};
```

---

## 五、功能安全设计 (ISO 26262)

### 5.1 ASIL等级分配

| 模块 | ASIL等级 | 安全措施 |
|------|----------|----------|
| 感知融合 | ASIL-B | 冗余传感器、交叉验证 |
| 决策控制 | ASIL-D | 双核锁步、Watchdog |
| 轨迹规划 | ASIL-C | 可行性校验、边界检查 |
| 执行器控制 | ASIL-D | 冗余CAN通道、故障降级 |

### 5.2 安全机制

1. **看门狗监控**: 每个任务执行周期 < 50ms，超时触发安全降级
2. **内存保护**: MPU/MMU隔离关键进程，防止内存越界
3. **冗余设计**: 双CAN-FD通道，主备切换 < 10ms
4. **故障诊断**: DTC (Diagnostic Trouble Code) 记录，OBD-II接口可读
5. **安全降级策略**:
   - 感知失效 → 降级为纯AEB
   - 规划失效 → 紧急制动
   - 执行器失效 → 保持当前状态 + 报警

---

## 六、开发工具链

### 6.1 NVIDIA Orin-X 开发环境

```bash
# DRIVE OS 6.0 安装
sudo apt install nvidia-driveos

# 交叉编译工具链
aarch64-buildroot-linux-gnu-g++

# CUDA编译
nvcc -arch=sm_87  # Orin的GPU架构

# TensorRT模型部署
trtexec --onnx=model.onnx --fp16 --saveEngine=model.engine

# DriveWorks示例
cd /usr/local/driveworks-5.0/samples
make && ./sample_autonomous_vehicle
```

### 6.2 Horizon J5 开发环境

```bash
# 天工开物工具链
hb_mapper makertbin --model model.onnx --quantization PTQ

# BPU模型部署
hb_build --model model.onnx --output model.bin

# AIDI平台模型优化
aidi optimize --input model.bin --target j5

# 踏歌中间件
taige run --config aet_config.yaml
```

### 6.3 Qualcomm SA8775P 开发环境

```bash
# SNPE模型转换
snpe-model-converter --input_model model.onnx --output model.dlc

# Hexagon DSP编译
hexagon-clang++ -mv73 -O3 control_algorithm.cpp

# Snapdragon Ride SDK
ride-build --target sa8775p --config aet.json
```

---

## 七、仿真测试

### 7.1 软件在环 (SIL)

```bash
# 使用CARLA仿真器
carla --world-port=2000

# 运行AET仿真
python run_aet_simulation.py --scenario dead_end_escape

# 测试指标
- 触发准确率: > 99.9%
- 误触发率: < 0.1次/万公里
- 决策延迟: < 50ms
- 轨迹跟踪误差: < 0.3m
```

### 7.2 硬件在环 (HIL)

```
测试台架:
├── dSPACE SCALEXIO (实时仿真机)
├── 车辆动力学模型 (CarSim/PreScan)
├── 传感器仿真 (摄像头、雷达、激光雷达注入)
└── AET域控制器 (Orin-X/J5/SA8775P)

测试用例:
- 1000+ 场景覆盖
- 边缘场景压力测试
- 故障注入测试
```

---

## 八、量产部署

### 8.1 硬件成本估算

| 部件 | 单价 (¥) | 数量 | 小计 (¥) |
|------|----------|------|----------|
| Orin-X域控制器 | 8,000 | 1 | 8,000 |
| 800万像素摄像头 | 300 | 8 | 2,400 |
| 128线激光雷达 | 3,000 | 1 | 3,000 |
| 4D成像雷达 | 800 | 5 | 4,000 |
| 超声波雷达 | 50 | 12 | 600 |
| **总计** | | | **18,000** |

### 8.2 软件部署流程

```
1. 算法开发 (Python/MATLAB)
   ↓
2. 代码生成 (C++/CUDA)
   ↓
3. 模型优化 (TensorRT/BPU/SNPE)
   ↓
4. 集成测试 (SIL/HIL)
   ↓
5. 实车测试 (封闭场地 → 公开道路)
   ↓
6. 功能安全认证 (ISO 26262)
   ↓
7. SOP量产
```

---

## 九、对标分析

### 9.1 行业同类技术

| 厂商 | 技术 | 特点 |
|------|------|------|
| **华为** | eAES | "边刹边让"，135km/h高速避让 |
| **蔚来** | AES | 行业唯一"避让前后夹击"方案 |
| **小鹏** | AES | 135km/h冰雪路面紧急避让 |
| **理想** | AET (本项目) | 自动紧急倒车，填补行业空白 |

### 9.2 技术优势

1. **行业首创**: AET自动紧急倒车是全新品类
2. **填补空白**: 解决"前进不行、侧向不行"的极端场景
3. **多平台支持**: Orin/J5/SA8775P三平台适配
4. **功能安全**: ISO 26262 ASIL-D认证设计

---

## 十、项目计划

| 阶段 | 时间 | 里程碑 |
|------|------|--------|
| 需求定义 | 2026 Q2 | PRD评审通过 |
| 算法开发 | 2026 Q3 | 核心算法完成 |
| 系统集成 | 2026 Q4 | 三平台适配完成 |
| SIL/HIL测试 | 2027 Q1 | 1000+场景测试通过 |
| 实车测试 | 2027 Q2 | 封闭场地测试完成 |
| 功能安全认证 | 2027 Q3 | TÜV认证通过 |
| SOP量产 | 2027 Q4 | 首车下线 |

---

**文档审批**

| 角色 | 姓名 | 日期 | 签字 |
|------|------|------|------|
| 产品经理 | | | |
| 技术负责人 | | | |
| 功能安全经理 | | | |
| 项目总监 | | | |
