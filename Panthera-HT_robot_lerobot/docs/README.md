# LeRobot Panthera-HT 使用文档

本文档包含 LeRobot Panthera-HT 机器人的完整使用指令、支持的算法以及常见问题解决方案。

---

## 目录

- [环境安装](#环境安装)
- [快速开始](#快速开始)
  - [数据采集](#数据采集)
    - [方式1：主从模式（双臂）](#方式1主从模式双臂)
    - [方式2：手动示教模式（单臂）](#方式2手动示教模式单臂)
  - [模型训练](#模型训练)
  - [模型评估](#模型评估)
  - [数据可视化](#数据可视化)
- [支持的训练算法](#支持的训练算法)
- [数据集结构说明](#数据集结构说明)
- [常见问题](#常见问题)
- [相机配置](#相机配置)

---

## 环境安装

### 1. 创建 Conda 环境（推荐）

```bash
# 创建 Python 3.10 环境
conda create -n lerobot python=3.10
conda activate lerobot
```

### 2. 安装 LeRobot 核心包

```bash
cd ~/Panthera-HT_LeRobot/Panthera-HT_lerobot/lerobot
pip install -e . -i https://pypi.tuna.tsinghua.edu.cn/simple
```

### 3. 安装 Panthera-HT 机器人适配包

```bash
cd ~/Panthera-HT_LeRobot/Panthera-HT_lerobot/Panthera-HT_robot_lerobot
pip install -e . -i https://pypi.tuna.tsinghua.edu.cn/simple
```

### 4. 安装依赖库

```bash
# 键盘控制库
pip install pynput -i https://pypi.tuna.tsinghua.edu.cn/simple

# 机器人动力学库（用于重力补偿）
pip install pin -i https://pypi.tuna.tsinghua.edu.cn/simple

# RealSense 相机驱动
pip install pyrealsense2 -i https://pypi.tuna.tsinghua.edu.cn/simple
# 或使用 conda
# conda install -c conda-forge pyrealsense2
```

### 5. 验证安装

```bash
# 查找相机
lerobot-find-cameras realsense

# 查看帮助
python lerobot_record.py --help
```

---

## 快速开始

> **重要提示：** 所有以下命令都需要在 `Panthera-HT_lerobot/lerobot/src/lerobot/scripts` 目录下运行。

```bash
# 进入脚本目录（假设您已在 Panthera-HT_LeRobot 项目根目录）
cd Panthera-HT_lerobot/lerobot/src/lerobot/scripts
```

### 数据采集

LeRobot Panthera-HT 支持三种数据采集方式：

#### 方式1：单臂主从模式

**适用场景**：有两条 Panthera 机器人臂（1个 Leader + 1个 Follower）

**工作原理**：
- Leader 臂：人工操作，提供演示动作
- Follower 臂：跟随 Leader 的动作并记录数据

**命令：**

```bash
python lerobot_record.py \
  --robot.type=panthera_follower \
  --teleop.type=panthera_leader \
  --dataset.repo_id=local/panthera_test_3_21_0 \
  --dataset.single_task="single_arm_task" \
  --dataset.num_episodes=50 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --dataset.episode_time_s=70 \
  --play_sounds=false
```

**参数说明：**
- `--robot.type=panthera_follower`: 单臂模式
- `--teleop.type=panthera_leader`: 主控端 ⚠️ **主从模式必须有此参数**
- `--dataset.repo_id`: 数据集保存位置
- `--dataset.single_task`: 任务名称
- `--dataset.num_episodes`: 采集的回合数
- `--dataset.episode_time_s`: 每回合时长（秒）

**录制行为说明：**

1. **录制期间**：从臂（follower）实时跟随主臂（leader）的动作
2. **录制完成后**（0.5秒后自动触发）：
   - 系统显示"进入位置保持模式，保持当前位置"
   - 从臂使用 PD 控制 + 重力补偿稳定保持在当前位置
3. **手动复位环境**：在录制间隙时间内，手动将机械臂和环境复位到初始状态
4. **开始下一次录制**：
   - 系统显示"退出位置保持模式"
   - 从臂恢复正常跟随主臂

---

#### 方式2：单臂手动示教模式

**适用场景**：只有一条 Panthera 机器人臂

**工作原理**：
- 机器人进入示教模式（只有重力补偿，零刚度）
- 人直接手动移动机器人臂
- 系统记录机器人的位置和相机图像

**命令：**

```bash
python lerobot_record.py \
  --robot.type=panthera_follower \
  --dataset.repo_id=local/panthera_teaching_test2 \
  --dataset.single_task="teaching_task" \
  --dataset.num_episodes=20 \
  --dataset.episode_time_s=20 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

**⚠️ 关键区别：没有 `--teleop.type` 参数！**

---

#### 方式3：双臂协同手动示教模式

**适用场景**：有两条 Panthera 机器人臂，用于双臂协同任务训练

**工作原理**：
- 两条机器人臂同时进入示教模式（只有重力补偿）
- 人直接手动移动两条机器人臂
- 系统同时记录两条臂的位置和相机图像
- 用于训练双臂协同操作任务

**相机要求：**
- 左臂手腕相机 (D405: 352122272797)
- 右臂手腕相机 (D405: 352122273105)
- 顶部俯视相机 (D435: 408322072614) ⚠️ **必须**

**命令：**

```bash
python lerobot_record.py \
  --robot.type=panthera_dual_follower \
  --dataset.repo_id=local/dual_arm_teaching \
  --dataset.single_task="dual_arm_task" \
  --dataset.num_episodes=20 \
  --dataset.episode_time_s=30 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

**⚠️ 关键区别：**
- 使用 `--robot.type=panthera_dual_follower`
- **没有** `--teleop.type` 参数（手动示教模式）

**优势：**
- ✅ 适合双臂协同操作任务（如双手抓取、协同搬运）
- ✅ 可以同时控制两条臂的动作
- ✅ 操作更直观（直接移动机器人）

---

#### 如何在三种模式之间切换

**切换非常简单，只需修改命令参数：**

**1. 单臂主从模式（2条臂，Leader控制）：**
```bash
python lerobot_record.py \
  --robot.type=panthera_follower \
  --teleop.type=panthera_leader \
  --dataset.repo_id=local/your_dataset \
  ...
```

**2. 单臂手动示教模式（1条臂，手动拖动）：**
```bash
python lerobot_record.py \
  --robot.type=panthera_follower \
  # 不加 --teleop.type 参数
  --dataset.repo_id=local/your_dataset \
  ...
```

**3. 双臂协同手动示教模式（2条臂，手动拖动）：**
```bash
python lerobot_record.py \
  --robot.type=panthera_dual_follower \
  # 不加 --teleop.type 参数
  --dataset.repo_id=local/your_dataset \
  ...
```

**关键点：**
- ✅ `panthera_follower` + `panthera_leader` → 单臂主从模式（2条臂）
- ✅ `panthera_follower` 无 `--teleop.type` → 单臂手动示教（1条臂）
- ✅ `panthera_dual_follower` 无 `--teleop.type` → 双臂协同手动示教（2条臂，需顶视相机）

**推理阶段（两种模式都一样）：**

无论使用哪种方式采集数据，推理时的命令都相同：

```bash
python lerobot_record.py \
  --robot.type=panthera_follower \
  --policy.path=outputs/train/your_model/checkpoints/001000/pretrained_model \
  --dataset.repo_id=local/eval_test \
  --dataset.num_episodes=1
```

### 模型训练

#### 1. ACT (Action Chunking with Transformers)

```bash
python lerobot_train.py \
  --dataset.repo_id=local/panthera_test_3_16_0 \
  --policy.type=act \
  --policy.n_obs_steps=1 \
  --policy.n_action_steps=50 \
  --policy.chunk_size=50 \
  --policy.use_vae=true \
  --policy.kl_weight=10.0 \
  --policy.optimizer_lr=1e-4 \
  --policy.dropout=0.1 \
  --dataset.image_transforms.enable=true \
  --dataset.image_transforms.max_num_transforms=3 \
  --dataset.image_transforms.random_order=false \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/panthera_test_3_16_3\
  --wandb.enable=false \
  --batch_size=4 \
  --steps=5000 \
  --save_freq=5000 \
  --log_freq=100

```

#### 2. Diffusion Policy

```bash
python lerobot_train.py \
  --dataset.repo_id=local/panthera_gaoqing_test5 \
  --policy.type=diffusion \
  --policy.n_obs_steps=2 \
  --policy.horizon=16 \
  --policy.n_action_steps=8 \
  --output_dir=outputs/train/panthera_diffusion \
  --wandb.enable=true \
  --wandb.project="lerobot panthera-HT" \
  --batch_size=4 \
  --steps=100000 \
  --save_freq=10000 \
  --log_freq=100
```

#### 3. VQBeT (Vector Quantized Behavior Transformer)

```bash
python lerobot_train.py \
  --dataset.repo_id=local/panthera_gaoqing_test5 \
  --policy.type=vqbet \
  --policy.n_obs_steps=1 \
  --policy.chunk_size=100 \
  --output_dir=outputs/train/panthera_vqbet \
  --wandb.enable=true \
  --wandb.project="lerobot panthera-HT" \
  --batch_size=4 \
  --steps=100000 \
  --save_freq=10000 \
  --log_freq=100
```

#### 4. TDMPC (Temporal Difference Model Predictive Control)

```bash
python lerobot_train.py \
  --dataset.repo_id=local/panthera_gaoqing_test5 \
  --policy.type=tdmpc \
  --output_dir=outputs/train/panthera_tdmpc \
  --wandb.enable=true \
  --wandb.project="lerobot panthera-HT" \
  --batch_size=4 \
  --steps=100000 \
  --save_freq=10000 \
  --log_freq=100
```

#### 5. PI0 (Vision-Language Policy)

```bash
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True python lerobot_train.py \
  --dataset.repo_id=local/panthera_test_3_16_0 \
  --policy.type=pi0 \
  --policy.push_to_hub=false \
  --policy.paligemma_variant=gemma_300m \
  --policy.action_expert_variant=gemma_300m \
  --policy.gradient_checkpointing=true \
  --policy.dtype=bfloat16 \
  --policy.chunk_size=50 \
  --policy.n_action_steps=25 \
  --policy.image_resolution="[224,224]" \
  --batch_size=4 \
  --steps=150000 \
  --save_freq=10000 \
  --eval_freq=10000 \
  --output_dir=outputs/train/panthera_pi0_optimized_3_16_3 \
  2>&1 | tee training_pi0_optimized.log
```

**训练参数说明：**
- `--policy.type`: 训练算法类型
- `--batch_size`: 批次大小
- `--steps`: 训练步数
- `--save_freq`: 模型保存频率
- `--log_freq`: 日志记录频率
- `--wandb.enable`: 是否启用 Weights & Biases 日志

### 模型评估

使用训练好的模型进行推理评估：

```bash
python lerobot_record.py \
  --robot.type=panthera_follower \
  --policy.path=outputs/train/panthera_test_3_16_3/checkpoints/005000/pretrained_model \
  --dataset.repo_id=local/eval_panthera_test_3_16_6 \
  --dataset.single_task="gaoqing_test" \
  --dataset.num_episodes=20 \
  --dataset.episode_time_s=60 \
  --dataset.push_to_hub=false \
  --display_data=false \
  --play_sounds=false
```

**参数说明：**
- `--policy.path`: 训练好的模型路径
- `--dataset.repo_id`: 评估结果保存位置
- 其他参数与数据采集类似

### 数据可视化

可视化已采集的数据集：

```bash
python lerobot_dataset_viz.py \
  --repo-id local/panthera_test_3_21_0 \
  --episode-index 0 \
  --batch-size 8 \
  --output-dir ./viz_output
```

**参数说明：**
- `--repo-id`: 数据集 ID
- `--episode-index`: 要可视化的回合索引
- `--batch-size`: 批次大小
- `--output-dir`: 输出目录

---

## 支持的训练算法

LeRobot 支持以下 10 种训练算法：

| 算法 | 类型 | 主要超参数 | 适用场景 |
|------|------|-----------|---------|
| **act** | Action Chunking with Transformers | `n_obs_steps`, `n_action_steps`, `chunk_size` | 通用，适合长序列动作 |
| **diffusion** | Diffusion Policy | `n_obs_steps`, `horizon`, `n_action_steps` | 适合复杂动作分布 |
| **tdmpc** | Temporal Difference MPC | 主要使用默认参数 | 模型预测控制 |
| **vqbet** | Vector Quantized Behavior Transformer | `n_obs_steps`, `chunk_size` | 离散化动作空间 |
| **sac** | Soft Actor-Critic | 强化学习参数 | 在线强化学习 |
| **pi0** | PI0 Policy | 视觉语言模型参数 | 视觉语言任务 |
| **pi05** | PI0.5 Policy | 视觉语言模型参数 | 视觉语言任务 |
| **smolvla** | SmolVLA | 视觉语言模型参数 | 轻量级视觉语言 |
| **groot** | Groot Policy | 多模态参数 | 多模态任务 |
| **xvla** | XVLA Policy | 视觉语言模型参数 | 跨模态任务 |

### 算法切换方法

只需修改 `--policy.type` 参数即可切换算法。例如：

```bash
# 切换到 Diffusion Policy
python lerobot_train.py --policy.type=diffusion ...

# 切换到 VQBeT
python lerobot_train.py --policy.type=vqbet ...
```

### 查看算法特定参数

```bash
# 查看某个算法的所有可用参数
python lerobot_train.py --policy.type=diffusion --help
```

### 算法配置文件位置

每个算法的详细配置文件位于：
- `lerobot/src/lerobot/policies/act/configuration_act.py`
- `lerobot/src/lerobot/policies/diffusion/configuration_diffusion.py`
- `lerobot/src/lerobot/policies/vqbet/configuration_vqbet.py`
- 等等...

### 算法选择建议

1. **首次尝试新算法**：使用默认参数
2. **根据训练效果**：再调整超参数
3. **注意**：不同算法可能需要不同的 `batch_size` 和学习率

---

## 数据集结构说明

LeRobot 数据集采用标准化的目录结构：

```
local/eval_gaoqing_test5/
├── meta/                          # 元数据目录
│   ├── info.json                  # 数据集配置信息
│   ├── stats.json                 # 统计信息
│   ├── tasks.parquet              # 任务信息
│   └── episodes/                  # 记录片段的元数据
├── data/                          # 实际数据
│   └── *.parquet                  # Parquet 格式数据文件
└── videos/                        # 视频数据
    ├── observation.images.top/    # 顶部摄像头视频 (480x640, 30fps)
    └── observation.images.wrist/  # 手腕摄像头视频 (480x640, 30fps)
```

### 文件说明

- **info.json**: 包含机器人类型、帧率、特征定义等配置信息
- **stats.json**: 数据集的统计信息（均值、方差等）
- **tasks.parquet**: 任务描述和标签
- **data/*.parquet**: 存储机器人状态、动作等数值数据
- **videos/**: 存储观测视频数据

---

## 常见问题

### 1. 数据集路径配置问题

**问题描述：**
训练或可视化时出现路径错误，例如：
- `FileNotFoundError: .../local/panthera_gaoqing_test/local/panthera_gaoqing_test/meta/info.json`（路径重复）
- `FileNotFoundError: .../Data Collection Dataset/meta/info.json`（缺少 repo_id）

**原因：**
LeRobot 的路径处理逻辑需要正确配置。系统使用以下逻辑：
1. `default.py` 中的 `__post_init__` 方法会自动构建完整路径（包含 repo_id）
2. `LeRobotDataset` 和 `LeRobotDatasetMetadata` 直接使用提供的 root 路径
3. 如果路径处理不一致，会导致路径重复或缺失

**已修复的文件：**
- `lerobot/src/lerobot/configs/default.py:40-53` - 自动追加 repo_id 到 root 路径
- `lerobot/src/lerobot/datasets/lerobot_dataset.py:683` - 不额外追加 repo_id
- `lerobot/src/lerobot/scripts/lerobot_dataset_viz.py:270-272` - 在调用前追加 repo_id

**验证修复：**
```bash
# 训练命令应该正常工作
python lerobot_train.py --dataset.repo_id=local/panthera_gaoqing_test ...

# 可视化命令应该正常工作
python lerobot_dataset_viz.py --repo-id local/panthera_gaoqing_test ...
```

**数据集目录结构：**
```
Panthera-HT_lerobot_dataset/
└── Data Collection Dataset/
    └── local/
        └── panthera_gaoqing_test/    ← 完整的数据集路径
            ├── meta/
            │   ├── info.json
            │   ├── stats.json
            │   └── tasks.parquet
            ├── data/
            └── videos/
```

### 2. 为什么会运行错误路径的代码？

**问题描述：**
运行 `python lerobot_record.py --teleop.type=panthera_leader` 时，Python 加载了错误路径的代码。

**原因：**
Python 按照 `sys.path` 的顺序搜索模块：
1. 首先搜索已安装的包（通过 `pip install -e` 安装的）
2. 然后搜索环境变量 `PYTHONPATH` 中的路径
3. 最后搜索当前目录

如果之前在其他目录（如 `/home/sunteng/Panthera-HT_lerobot/`）执行过 `pip install -e .`，Python 会优先加载那个路径的代码。

**解决方案 1：重新安装当前路径的 lerobot（推荐）**

```bash
cd /home/sunteng/桌面/Panthera-HT_LeRobot/Panthera-HT_lerobot/lerobot
pip uninstall lerobot -y
pip install -e .
```

这会更新 `.pth` 文件，指向当前路径。

**解决方案 2：直接修改 .pth 文件**

找到并编辑文件：
```
/home/sunteng/anaconda3/envs/lerobot/lib/python3.10/site-packages/__editable__.lerobot-0.4.3.pth
```

将路径修改为当前工作目录。

### 3. 不同算法的超参数差异

不同算法有不同的关键超参数：

| 算法 | 关键超参数 |
|------|-----------|
| ACT | `n_obs_steps`, `n_action_steps`, `chunk_size` |
| Diffusion | `n_obs_steps`, `horizon`, `n_action_steps` |
| VQBeT | `n_obs_steps`, `chunk_size` |
| TDMPC | 主要使用默认参数 |

**建议：**
- 首次尝试新算法时，先使用默认参数
- 根据训练效果再调整超参数
- 不同算法可能需要不同的 `batch_size` 和学习率

### 3. 如何查看所有可用参数？

```bash
python lerobot_train.py --policy.type=<算法名> --help
```

例如：
```bash
python lerobot_train.py --policy.type=diffusion --help
```

---

## 相机配置

### 相机序列号说明

每个 RealSense 相机都有唯一的出厂序列号（如 `352122273105`），类似于设备的"身份证号"。

### 检测相机序列号

LeRobot 提供了专门的工具来查找相机序列号：

```bash
# 方法1：只查找 RealSense 相机
lerobot-find-cameras realsense

# 方法2：查找所有相机（包括 OpenCV 和 RealSense）
lerobot-find-cameras

# 方法3：查找并保存测试图片
lerobot-find-cameras realsense --output-dir ./test_images --record-time-s 2
```

**输出示例：**
```
--- Detected Cameras ---
Camera #0:
  Type: RealSense
  Id: 352122273105          ← 这就是序列号
  Name: Intel RealSense D405
  Default stream profile:
    Width: 640
    Height: 480
    Fps: 30
--------------------
Camera #1:
  Type: RealSense
  Id: 948122071707          ← 这就是序列号
  Name: Intel RealSense D435
  ...
```

### 更换相机后的配置步骤

如果更换了新相机，需要：

1. **运行检测命令：**
   ```bash
   lerobot-find-cameras realsense
   ```

2. **记录新的序列号**（例如：`123456789012`）

3. **修改配置文件：**

   编辑 `lerobot_robot_panthera/src/lerobot_robot_panthera/panthera_follower.py:40-43`：

   ```python
   camera_map = {
       "123456789012": "wrist",  # 新的 D405 序列号
       "948122071707": "top"     # 保持不变
   }
   ```

4. **更新 fallback 配置（第 77-94 行）：**

   ```python
   "wrist": RealSenseCameraConfig(
       serial_number_or_name="123456789012",  # 更新这里
       ...
   )
   ```

### 相机型号选择

- **D405**：短距离相机（工作距离 7-50cm），适合 **wrist**（手腕）位置
- **D435**：标准距离相机（工作距离 30-300cm），适合 **top**（顶部俯视）位置

---

## 其他资源

- **配置文件位置**: `lerobot/src/lerobot/policies/*/configuration_*.py`
- **机器人配置**: `lerobot_robot_panthera/src/lerobot_robot_panthera/`
- **训练日志**: 使用 Weights & Biases (wandb) 查看训练过程

---

## 许可证

请参考项目根目录的 LICENSE 文件。

---

## 贡献

欢迎提交 Issue 和 Pull Request！
