# TransformeHeteroCalib

异构传感器标定数据格式转换工具

## 项目简介

本工具用于将东风格式的传感器标定数据转换为智控格式，支持相机和激光雷达的标定数据转换。

## 功能特性

- ✅ 相机内参转换（CameraMatrix → K矩阵，DistCoeffs → D）
- ✅ 相机外参转换（罗德里格斯向量 → 四元数）
- ✅ 激光雷达外参转换（欧拉角 → 四元数）
- ✅ JSON格式 → YAML格式
- ✅ 支持7个相机的批量转换
- ✅ 支持RS128激光雷达转换

## 相机映射关系

| 东风数据 | 位置 | 智控数据 |
|---------|------|---------|
| 128和相机1.json | FN (车顶前视左 30°) | camera_01 |
| 128和相机2.json | FW (车顶前视右 120°) | camera_02 |
| 128和相机3.json | RR (右翼子板后视 60°) | camera_06 |
| 128和相机4.json | FR (车顶右前视 120°) | camera_04 |
| 128和相机5.json | RN (后视 60°) | camera_07 |
| 128和相机6.json | FL (车顶左前视 120°) | camera_03 |
| 128和相机7.json | RL (左翼子板后视 60°) | camera_05 |

## 激光雷达映射

- RS128 → main (lidar_01)

## 依赖项

```bash
pip install numpy scipy pyyaml
```

## 使用方法

### 1. 准备数据

将东风格式的JSON文件放入 `东风数据/` 文件夹：
```
东风数据/
├── 128和相机1.json
├── 128和相机2.json
├── ...
└── 128和相机7.json
```

### 2. 运行转换脚本

```bash
python convert_calibration.py
```

### 3. 获取结果

转换后的文件将保存在 `convDF/` 文件夹中：
```
convDF/
├── camera/
│   ├── camera_01_intrinsics.yaml
│   ├── camera_01_extrinsics.yaml
│   ├── ...
│   └── camera_07_extrinsics.yaml
└── lidar/
    └── main_extrinsics.yaml
```

## 转换说明

### 相机内参转换

- **CameraMatrix (3×3)** → **K (9元素数组)**
- **DistCoeffs (14个)** → **D (前5个，plumb_bob模型)**
- 添加默认图像尺寸：3840×2160（可在脚本中修改）

### 相机外参转换

- **Rotation (罗德里格斯向量)** → **Quaternion (四元数)**
- **Translation (数组)** → **Translation (字典)**
- Label格式：`camera_XX-lidar`

### 激光雷达外参转换

- **Euler Angles (Roll, Pitch, Yaw)** → **Quaternion**
- **Translation (X, Y, Z)** → **Translation (字典)**
- Label格式：`lidar_01-imu`

## 自定义配置

### 修改图像分辨率

编辑 `convert_calibration.py` 第40-41行：

```python
self.default_width = 3840   # 修改为实际宽度
self.default_height = 2160  # 修改为实际高度
```

### 修改输出路径

编辑 `convert_calibration.py` 第208行：

```python
target_dir = Path(__file__).parent / "convDF"  # 修改为目标路径
```

## 文件说明

- `convert_calibration.py` - 主转换脚本
- `转换可行性分析.md` - 详细的转换方案分析
- `转换结果说明.md` - 转换结果说明文档
- `.gitignore` - Git忽略文件配置

## 技术细节

### 坐标系转换

- 使用 `scipy.spatial.transform.Rotation` 进行旋转表示转换
- 罗德里格斯向量 → 旋转矩阵 → 四元数
- 欧拉角（ZYX顺序）→ 四元数

### 数据格式

- 输入：JSON格式（UTF-8-sig编码）
- 输出：YAML格式（UTF-8编码）

## 注意事项

1. 确保JSON文件使用UTF-8编码（支持BOM）
2. 转换前请备份原始数据
3. 验证转换后的标定数据是否符合预期
4. 畸变模型从14参数简化为5参数，需确认兼容性

## 版本信息

- Version: 1.0.0
- Date: 2026-01-06
- Python: 3.6+

## License

MIT License

## 作者

zycdengdeng
