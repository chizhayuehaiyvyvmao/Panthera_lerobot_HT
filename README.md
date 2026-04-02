# Panthera-HT LeRobot Integration 🤖

[![en](https://img.shields.io/badge/lang-English-blue.svg)](#english) [![中文](https://img.shields.io/badge/lang-简体中文-brown.svg)](#中文)

<div id="中文"></div>

## 中文

Panthera-HT 机器人与 LeRobot 框架的集成项目，支持模仿学习、数据采集和机器人学习算法。

### ✨ 主要特性

- **LeRobot 框架集成**：完整的机器人学习和控制功能
- **数据采集工具**：支持轨迹记录和数据集管理
- **模型训练**：模仿学习算法和评估工具
- **Panthera-HT 适配**：专为 Panthera-HT 六轴机械臂优化的接口

---

## 📁 项目结构

### 📁 lerobot
LeRobot 框架核心库，提供：
- 机器人控制算法
- 数据采集工具
- 模型训练框架
- 示例代码和文档

### 📁 Panthera-HT_robot_lerobot
Panthera-HT 与 LeRobot 的接口适配层：

```
Panthera-HT_robot_lerobot/
├── docs/                           # 文档
│   ├── README.md                  # 项目说明
│   └── Panthera_LeRobot_Integration_Guide.md  # 集成指南
├── src/                            # 源代码
│   └── lerobot_robot_panthera/    # 接口实现
└── pyproject.toml                  # 项目配置
```

**📖 文档：**
- [集成指南](Panthera-HT_robot_lerobot/docs/Panthera_LeRobot_Integration_Guide.md) - 详细集成步骤
- [项目说明](Panthera-HT_robot_lerobot/docs/README.md) - 快速开始

### 📁 Panthera-HT_lerobot_dataset
训练和评估数据集：

```
Panthera-HT_lerobot_dataset/
├── Data Collection Dataset/        # 数据采集
└── Model evaluation dataset/       # 模型评估
```

---

## 🚀 快速开始

### 前置要求

- Python 3.9+
- Panthera-HT SDK（需与本项目并行安装）

### 安装步骤

**1. 安装 Panthera-HT SDK**

SDK 应与本项目并行放置：

```bash
cd ..
git clone https://github.com/HighTorque-Robotics/Panthera-HT_SDK.git
```

目录结构：
```
Panthera-HT/
├── Panthera-HT_lerobot/    # 本项目
└── Panthera-HT_SDK/         # SDK
```

**2. 安装依赖**

```bash
cd Panthera-HT_lerobot
pip install -e lerobot
pip install -e Panthera-HT_robot_lerobot
```

**3. 开始使用**

查看集成文档：
- [集成指南](Panthera-HT_robot_lerobot/docs/Panthera_LeRobot_Integration_Guide.md)
- [项目说明](Panthera-HT_robot_lerobot/docs/README.md)

---

## 🔗 相关仓库

| 仓库 | 说明 |
|------|------|
| [Panthera-HT_Main](https://github.com/HighTorque-Robotics/Panthera-HT_Main) | 主项目仓库 |
| [Panthera-HT_SDK](https://github.com/HighTorque-Robotics/Panthera-HT_SDK) | SDK 开发包 |
| [Panthera-HT_Model](https://github.com/HighTorque-Robotics/Panthera-HT_Model) | 机械设计文件 |
| [Panthera-HT_ROS2](https://github.com/HighTorque-Robotics/Panthera-HT-ROS2) | ROS2 支持 |

---

## 🎬 视频演示

- [LeRobot 数据集模仿学习](https://www.bilibili.com/video/BV1GLi1BqETz/)

---

## 📝 许可证

本项目采用 [MIT 许可证](LICENSE)。

---

[![中文](https://img.shields.io/badge/lang-简体中文-brown.svg)](#中文) [![en](https://img.shields.io/badge/lang-English-blue.svg)](#english)

<div id="english"></div>

## English

Panthera-HT robot integration with LeRobot framework for imitation learning, data collection, and robot learning algorithms.

### ✨ Key Features

- **LeRobot Integration**: Complete robot learning and control
- **Data Collection**: Trajectory recording and dataset management
- **Model Training**: Imitation learning algorithms and evaluation
- **Panthera-HT Adapter**: Optimized interface for Panthera-HT 6-axis arm

---

## 📁 Project Structure

### 📁 lerobot
LeRobot framework core library

### 📁 Panthera-HT_robot_lerobot
Interface adapter for Panthera-HT

**📖 Documentation:**
- [Integration Guide](Panthera-HT_robot_lerobot/docs/Panthera_LeRobot_Integration_Guide.md)
- [Project README](Panthera-HT_robot_lerobot/docs/README.md)

### 📁 Panthera-HT_lerobot_dataset
Training and evaluation datasets

---

## 🚀 Quick Start

### Prerequisites

- Python 3.9+
- Panthera-HT SDK (parallel installation required)

### Installation

**1. Install Panthera-HT SDK**

```bash
cd ..
git clone https://github.com/HighTorque-Robotics/Panthera-HT_SDK.git
```

**2. Install Dependencies**

```bash
cd Panthera-HT_lerobot
pip install -e lerobot
pip install -e Panthera-HT_robot_lerobot
```

**3. Get Started**

See integration documentation for details.

---

## 🔗 Related Repositories

| Repository | Description |
|------------|-------------|
| [Panthera-HT_Main](https://github.com/HighTorque-Robotics/Panthera-HT_Main) | Main project |
| [Panthera-HT_SDK](https://github.com/HighTorque-Robotics/Panthera-HT_SDK) | SDK package |
| [Panthera-HT_Model](https://github.com/HighTorque-Robotics/Panthera-HT_Model) | Mechanical design |
| [Panthera-HT_ROS2](https://github.com/HighTorque-Robotics/Panthera-HT-ROS2) | ROS2 support |

---

## 🎬 Videos

- [LeRobot Dataset Imitation Learning](https://www.bilibili.com/video/BV1GLi1BqETz/)

---

## 📝 License

Licensed under the [MIT License](LICENSE).

---

<div align="center">
  <strong>Built with ❤️ by HighTorque Robotics</strong>
</div>
