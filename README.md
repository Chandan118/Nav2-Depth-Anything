# Nav2 Depth Anything V2 🚀

![Project Banner](banner.png)

## Overview

**Nav2 Depth Anything V2** is a ROS 2 package that integrates the state-of-the-art **Depth Anything V2** monocular depth estimation model with the **Nav2** (Navigation 2) stack. It enables robots equipped with only a single RGB camera to generate dense point clouds, which can be used by Nav2 costmap layers for obstacle avoidance and local planning.

This package bridges the gap between high-end vision models and practical robotic navigation, providing a robust solution for depth-less robotic platforms.

---

## Key Features

- 🛰️ **Monocular Depth to PointCloud2**: Converts single RGB images into ROS 2 standard point clouds.
- ⚡ **Real-time Inference**: Optimized for CUDA, MPS (Apple Silicon), and CPU execution.
- 🗺️ **Nav2 Integration**: Seamlessly feeds depth data into Nav2's costmap filters and obstacle layers.
- 🛠️ **Configurable Models**: Supports `vits`, `vitb`, and `vitl` model variants for different performance/accuracy trade-offs.

---

## Prerequisites

- **ROS 2**: Humble / Iron / Jazzy
- **Python**: 3.10+
- **Hardware**: NVIDIA GPU (CUDA) recommended; Apple Silicon (MPS) or high-end CPU supported.
- **Dependencies**:
  - `torch`
  - `torchvision`
  - `opencv-python`
  - `cv_bridge`

---

## Installation

### 1. Clone the Repository
```bash
cd ~/ros2_ws/src
git clone https://github.com/Chandan118/Nav2-Depth-Anything.git
```

### 2. Install Python Dependencies
```bash
pip install -r requirements.txt
# Ensure Depth Anything V2 is in your PYTHONPATH or installed
```

### 3. Download Weights
Place the Depth Anything V2 weights (e.g., `depth_anything_v2_vits.pth`) in the `models/` directory or specify the path in the parameters.

### 4. Build the Package
```bash
cd ~/ros2_ws
colcon build --packages-select nav2_depth_anything
source install/setup.bash
```

---

## Usage

### Launching the Depth Node
To start the depth estimation node with default parameters:

```bash
ros2 launch nav2_depth_anything depth_anything.launch.py
```

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `model_type` | string | `vits` | Model variant (`vits`, `vitb`, `vitl`) |
| `image_topic` | string | `/camera/image_raw` | Input RGB image topic |
| `cloud_topic` | string | `/depth_anything/pointcloud` | Output PointCloud2 topic |
| `device` | string | `cuda` | Execution device (`cuda`, `mps`, `cpu`) |
| `max_depth` | float | `10.0` | Maximum depth range in meters |

---

## Nav2 Configuration

To use the generated point cloud in Nav2, add the following to your `nav2_params.yaml`:

```yaml
obstacle_layer:
  enabled: True
  observation_sources: depth_anything_cloud
  depth_anything_cloud:
    topic: /depth_anything/pointcloud
    max_obstacle_height: 2.0
    clearing: True
    marking: True
    data_type: PointCloud2
```

---

## Acknowledgments

- **Depth Anything V2 Team**: For the incredible monocular depth estimation model.
- **Open Navigation (Nav2)**: For the industry-standard navigation framework.

---

## License
This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

---
**Developed by [Chandan Sheikder](https://github.com/Chandan118)**
