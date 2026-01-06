#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
标定数据转换脚本
功能：将东风数据格式转换为智控数据格式
"""

import json
import yaml
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation


class CalibrationConverter:
    """标定数据转换器"""

    def __init__(self, source_dir, target_dir):
        """
        初始化转换器

        Args:
            source_dir: 东风数据目录
            target_dir: 智控数据目录
        """
        self.source_dir = Path(source_dir)
        self.target_dir = Path(target_dir)

        # 相机映射关系：东风Cam编号 -> (智控camera编号, 位置标识)
        self.camera_mapping = {
            1: ('01', 'FN'),  # Cam1 -> camera_01
            2: ('02', 'FW'),  # Cam2 -> camera_02
            3: ('06', 'RR'),  # Cam3 -> camera_06
            4: ('04', 'FR'),  # Cam4 -> camera_04
            5: ('07', 'RN'),  # Cam5 -> camera_07
            6: ('03', 'FL'),  # Cam6 -> camera_03
            7: ('05', 'RL'),  # Cam7 -> camera_05
        }

        # 默认图像尺寸（可根据实际情况修改）
        self.default_width = 3840
        self.default_height = 2160

    def rodrigues_to_quaternion(self, rvec):
        """
        将罗德里格斯向量转换为四元数

        Args:
            rvec: 罗德里格斯向量 [rx, ry, rz]

        Returns:
            quaternion: 四元数字典 {x, y, z, w}
        """
        # 使用scipy的Rotation类进行转换
        rotation = Rotation.from_rotvec(rvec)
        quat = rotation.as_quat()  # 返回 [x, y, z, w]

        return {
            'x': float(quat[0]),
            'y': float(quat[1]),
            'z': float(quat[2]),
            'w': float(quat[3])
        }

    def euler_to_quaternion(self, roll, pitch, yaw):
        """
        将欧拉角（Roll, Pitch, Yaw）转换为四元数

        Args:
            roll: 横滚角（弧度）
            pitch: 俯仰角（弧度）
            yaw: 偏航角（弧度）

        Returns:
            quaternion: 四元数字典 {x, y, z, w}
        """
        # 使用scipy的Rotation类，按ZYX顺序（yaw-pitch-roll）
        rotation = Rotation.from_euler('ZYX', [yaw, pitch, roll])
        quat = rotation.as_quat()  # 返回 [x, y, z, w]

        return {
            'x': float(quat[0]),
            'y': float(quat[1]),
            'z': float(quat[2]),
            'w': float(quat[3])
        }

    def convert_intrinsics(self, cam_data, cam_id):
        """
        转换相机内参数据

        Args:
            cam_data: 东风数据中的Cam部分
            cam_id: 相机编号

        Returns:
            intrinsics_dict: 智控格式的内参字典
        """
        # 提取CameraMatrix (3x3矩阵)
        camera_matrix = cam_data['CameraMatrix']
        fx = camera_matrix[0][0]
        fy = camera_matrix[1][1]
        cx = camera_matrix[0][2]
        cy = camera_matrix[1][2]

        # 提取畸变系数（取前5个）
        dist_coeffs = cam_data['DistCoeffs'][:5]

        # 生成智控格式的内参
        intrinsics = {
            'sn': 'images',
            'type': 'pinhole',
            'distortion_model': 'plumb_bob',
            'width': self.default_width,
            'height': self.default_height,
            'D': [float(d) for d in dist_coeffs],
            'K': [float(fx), 0.0, float(cx),
                  0.0, float(fy), float(cy),
                  0.0, 0.0, 1.0],
            'aver_error': 0.0
        }

        return intrinsics

    def convert_extrinsics(self, cam_data, cam_id):
        """
        转换相机外参数据

        Args:
            cam_data: 东风数据中的Cam部分
            cam_id: 相机编号（智控格式，如'01'）

        Returns:
            extrinsics_dict: 智控格式的外参字典
        """
        # 提取罗德里格斯向量和平移向量
        rvec = np.array(cam_data['Rotation'])
        tvec = cam_data['Translation']

        # 转换为四元数
        quaternion = self.rodrigues_to_quaternion(rvec)

        # 生成智控格式的外参
        extrinsics = {
            'transform': {
                'rotation': quaternion,
                'translation': {
                    'x': float(tvec[0]),
                    'y': float(tvec[1]),
                    'z': float(tvec[2])
                }
            },
            'label': f'camera_{cam_id}-lidar'
        }

        return extrinsics

    def save_yaml(self, data, filepath):
        """
        保存YAML文件

        Args:
            data: 要保存的数据字典
            filepath: 目标文件路径
        """
        filepath = Path(filepath)
        filepath.parent.mkdir(parents=True, exist_ok=True)

        with open(filepath, 'w', encoding='utf-8') as f:
            yaml.dump(data, f, default_flow_style=False, allow_unicode=True, sort_keys=False)

        print(f"[OK] 已保存: {filepath}")

    def convert_single_camera(self, cam_num):
        """
        转换单个相机的标定数据

        Args:
            cam_num: 东风相机编号 (1-7)
        """
        # 读取东风JSON文件
        json_file = self.source_dir / f"128和相机{cam_num}.json"

        if not json_file.exists():
            print(f"[WARNING] 文件不存在: {json_file}")
            return

        with open(json_file, 'r', encoding='utf-8-sig') as f:
            data = json.load(f)

        cam_data = data['Cam']

        # 获取对应的智控相机编号
        target_cam_id, position = self.camera_mapping[cam_num]

        print(f"\n转换 Cam{cam_num} ({position}) -> camera_{target_cam_id}")

        # 转换内参
        intrinsics = self.convert_intrinsics(cam_data, target_cam_id)
        intrinsics_file = self.target_dir / 'camera' / f'camera_{target_cam_id}_intrinsics.yaml'
        self.save_yaml(intrinsics, intrinsics_file)

        # 转换外参
        extrinsics = self.convert_extrinsics(cam_data, target_cam_id)
        extrinsics_file = self.target_dir / 'camera' / f'camera_{target_cam_id}_extrinsics.yaml'
        self.save_yaml(extrinsics, extrinsics_file)

    def convert_lidar(self):
        """
        转换激光雷达标定数据
        从第一个JSON文件中提取Lidar数据（所有文件中Lidar数据相同）
        """
        print("\n转换 Lidar (RS128) -> main")

        # 读取第一个JSON文件获取Lidar数据
        json_file = self.source_dir / "128和相机1.json"

        if not json_file.exists():
            print("[WARNING] 文件不存在: {json_file}")
            return

        with open(json_file, 'r', encoding='utf-8-sig') as f:
            data = json.load(f)

        lidar_data = data['Lidar']

        # 提取欧拉角和平移向量
        roll = lidar_data['Rollvalue']
        pitch = lidar_data['Pitchvalue']
        yaw = lidar_data['Yawvalue']
        x = lidar_data['Xvalue']
        y = lidar_data['Yvalue']
        z = lidar_data['Zvalue']

        # 转换为四元数
        quaternion = self.euler_to_quaternion(roll, pitch, yaw)

        # 生成智控格式的Lidar外参
        lidar_extrinsics = {
            'transform': {
                'rotation': quaternion,
                'translation': {
                    'x': float(x),
                    'y': float(y),
                    'z': float(z)
                }
            },
            'label': 'lidar_01-imu'
        }

        # 保存文件
        lidar_file = self.target_dir / 'lidar' / 'main_extrinsics.yaml'
        self.save_yaml(lidar_extrinsics, lidar_file)

    def convert_all(self):
        """转换所有相机和激光雷达的标定数据"""
        print("=" * 60)
        print("开始转换标定数据：东风格式 -> 智控格式")
        print("=" * 60)

        # 转换相机数据
        for cam_num in range(1, 8):  # Cam1 到 Cam7
            try:
                self.convert_single_camera(cam_num)
            except Exception as e:
                print(f"[ERROR] 转换 Cam{cam_num} 时出错: {e}")
                import traceback
                traceback.print_exc()

        # 转换激光雷达数据
        try:
            self.convert_lidar()
        except Exception as e:
            print(f"[ERROR] 转换 Lidar 时出错: {e}")
            import traceback
            traceback.print_exc()

        print("\n" + "=" * 60)
        print("转换完成！")
        print("=" * 60)


def main():
    """主函数"""
    # 设置路径
    source_dir = Path(__file__).parent / "东风数据"
    target_dir = Path(__file__).parent / "convDF"

    # 创建转换器并执行转换
    converter = CalibrationConverter(source_dir, target_dir)
    converter.convert_all()

    # 显示转换映射关系
    print("\n相机映射关系：")
    print("-" * 60)
    for dongfeng_id, (zhikong_id, position) in converter.camera_mapping.items():
        print(f"  128和相机{dongfeng_id}.json ({position}) -> camera_{zhikong_id}")
    print("-" * 60)

    print("\nLidar映射关系：")
    print("-" * 60)
    print("  RS128 -> main (lidar_01)")
    print("-" * 60)


if __name__ == "__main__":
    main()
