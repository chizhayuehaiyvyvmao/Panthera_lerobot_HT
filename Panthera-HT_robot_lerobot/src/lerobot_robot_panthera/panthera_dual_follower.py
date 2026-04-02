import numpy as np
import yaml
import os
import sys
import logging
import time
import threading
from functools import cached_property
from dataclasses import dataclass, field
from collections import deque

#  import lerobot

from lerobot.robots.robot import Robot
from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.cameras import CameraConfig
from lerobot.cameras.configs import ColorMode, Cv2Rotation
from lerobot.cameras.realsense.camera_realsense import RealSenseCamera
from lerobot.cameras.realsense.configuration_realsense import RealSenseCameraConfig
from lerobot.cameras.opencv.camera_opencv import OpenCVCamera
from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.robots.config import RobotConfig


from .motors.panthera_motors_bus import PantheraMotorsBus

logger = logging.getLogger(__name__)

def default_cameras_factory() -> dict[str, CameraConfig]:
    """
    智能配置 RealSense 相机：
    - 检测到3个相机 → 双臂+顶部模式（left_wrist + right_wrist + top）
    - 检测到2个D405 → 双臂模式（left_wrist + right_wrist）
    - 检测到1个D405 → 单臂模式（wrist）
    - 检测到1个D405 + 1个D435 → 单臂+顶部模式（wrist + top）

    相机序列号映射：
    - D405 (352122273105) -> 右臂手腕
    - D405 (352122272797) -> 左臂手腕
    - D435 (948122071707) -> 顶部俯视
    """
    try:
        available_cameras = RealSenseCamera.find_cameras()
        cameras = {}

        if available_cameras:
            found_serials = [c["id"] for c in available_cameras]
            logger.info(f"检测到 RealSense 相机: {found_serials}")

            # 已知相机序列号
            d405_right = "352122273105"  # 右臂手腕
            d405_left = "352122272797"   # 左臂手腕
            d435_top = "408322072614"    # 顶部俯视

            # 检测已连接的相机
            has_right = d405_right in found_serials
            has_left = d405_left in found_serials
            has_top = d435_top in found_serials

            # ==================== 强制要求：必须有D435顶视相机 ====================
            if not has_top:
                raise RuntimeError(
                    f"❌ 错误：未检测到D435顶视相机（序列号: {d435_top}）\n"
                    f"检测到的相机: {found_serials}\n"
                    f"双臂主从控制必须配置顶视相机才能使用！"
                )
            logger.info(f"✓ 检测到D435顶视相机（序列号: {d435_top}）")
            # ==================== 强制要求结束 ====================

            camera_map = {}

            # 根据检测到的相机组合决定配置模式
            if has_left and has_right:
                # 双臂+顶部模式（必须有顶视相机）
                logger.info("检测到3个相机，配置为双臂+顶部模式")
                camera_map = {
                    d405_right: "right_wrist",
                    d405_left: "left_wrist",
                    d435_top: "top"
                }
            elif has_right or has_left:
                # 单臂+顶部模式（必须有顶视相机）
                logger.info("检测到1个D405和1个D435，配置为单臂+顶部模式")
                wrist_serial = d405_right if has_right else d405_left
                camera_map = {
                    wrist_serial: "wrist",
                    d435_top: "top"
                }
            else:
                # 仅顶部相机
                logger.info("仅检测到D435顶部相机")
                camera_map = {d435_top: "top"}

            # 配置检测到的相机
            for cam_info in available_cameras:
                serial = cam_info["id"]

                if serial in camera_map:
                    key = camera_map[serial]
                    logger.info(f"配置相机 {key} (序列号: {serial})")

                    cameras[key] = RealSenseCameraConfig(
                        serial_number_or_name=serial,
                        fps=30,
                        width=640,
                        height=480,
                        color_mode=ColorMode.RGB,
                        use_depth=False,
                        rotation=Cv2Rotation.NO_ROTATION
                    )

            if cameras:
                return cameras

    except Exception as e:
        logger.error(f"自动检测 RealSense 相机失败: {e}")
        raise RuntimeError(
            f"❌ 相机检测失败: {e}\n"
            "双臂主从控制必须配置D435顶视相机才能使用！"
        )

    # 如果没有检测到任何相机，抛出错误
    raise RuntimeError(
        "❌ 未检测到任何RealSense相机\n"
        "双臂主从控制必须配置D435顶视相机才能使用！"
    )

@RobotConfig.register_subclass("panthera_dual_follower")
@dataclass
class PantheraDualFollowerConfig(RobotConfig):
    # 左臂配置文件路径
    left_param_path: str = "robot_param/LeftFollower.yaml"
    # 右臂配置文件路径
    right_param_path: str = "robot_param/Follower.yaml"
    cameras: dict[str, CameraConfig] = field(default_factory=default_cameras_factory)

class PantheraDualFollower(Robot):
    """
    Panthera 双臂从动机器人实现
    管理两条独立的从动臂用于协同任务
    """
    config_class = PantheraDualFollowerConfig
    name = "panthera_dual_follower"

    def __init__(self, config):
        super().__init__(config)
        self.config = config

        # ==================== 双臂配置：解析左臂和右臂路径 ====================
        def resolve_param_path(param_path):
            """解析配置文件路径"""
            if not os.path.isabs(param_path):
                if not os.path.exists(param_path):
                    curr_file = os.path.abspath(__file__)
                    panthera_ht_lerobot = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(curr_file)))))
                    panthera_sdk_path = os.path.join(panthera_ht_lerobot, "Panthera-HT_SDK", "panthera_python", param_path)
                    logger.info(f"在 SDK 路径下查找配置文件: {panthera_sdk_path}")
                    if os.path.exists(panthera_sdk_path):
                        return panthera_sdk_path
                    else:
                        logger.warning(f"SDK 路径下未找到配置文件: {panthera_sdk_path}")
            return param_path

        left_param_path = resolve_param_path(config.left_param_path)
        right_param_path = resolve_param_path(config.right_param_path)

        logger.info(f"左臂配置: {left_param_path}")
        logger.info(f"右臂配置: {right_param_path}")

        # 创建左臂和右臂的电机总线
        self.left_bus = PantheraMotorsBus(left_param_path)
        self.right_bus = PantheraMotorsBus(right_param_path)

        # ==================== 加载左臂和右臂的关节名称 ====================
        self.left_joint_names = []
        self.right_joint_names = []

        try:
            with open(left_param_path, 'r', encoding='utf-8') as f:
                left_yaml = yaml.safe_load(f)
                self.left_joint_names = left_yaml.get('kinematics', {}).get('joint_names', [])
        except Exception as e:
            logger.error(f"从 {left_param_path} 加载左臂配置失败: {e}")

        try:
            with open(right_param_path, 'r', encoding='utf-8') as f:
                right_yaml = yaml.safe_load(f)
                self.right_joint_names = right_yaml.get('kinematics', {}).get('joint_names', [])
        except Exception as e:
            logger.error(f"从 {right_param_path} 加载右臂配置失败: {e}")

        # 添加夹爪
        if len(self.left_joint_names) == 6:
            self.left_joint_names.append("gripper")
            logger.info("左臂：添加夹爪到 joint_names")

        if len(self.right_joint_names) == 6:
            self.right_joint_names.append("gripper")
            logger.info("右臂：添加夹爪到 joint_names")

        # 合并关节名称（添加 left_ 和 right_ 前缀）
        self.joint_names = []
        for name in self.left_joint_names:
            self.joint_names.append(f"left_{name}")
        for name in self.right_joint_names:
            self.joint_names.append(f"right_{name}")

        logger.info(f"双臂关节名称: {self.joint_names}")

        self.cameras = make_cameras_from_configs(config.cameras)

        # ==================== 电机映射（左臂和右臂分别映射）====================
        self.left_motor_map_inv = {}
        self.left_motor_map = {}
        self.right_motor_map_inv = {}
        self.right_motor_map = {}

        # 初始化线程和状态变量
        self._thread = None
        self._stop_event = threading.Event()
        self._obs_lock = threading.Lock()
        self._latest_motor_pos = None
        self._last_action_time = 0.0

        # 摩擦补偿参数（默认值与Leader匹配）
        self.fc = getattr(config, "fc", (0.2, 0.15, 0.15, 0.15, 0.04, 0.04))
        self.fv = getattr(config, "fv", (0.06, 0.06, 0.06, 0.03, 0.02, 0.02))
        self.vel_threshold = getattr(config, "vel_threshold", 0.02)

        # 示教模式
        self.teaching_mode = False

    @property
    def _motors_ft(self):
        return {f"{name}.pos": float for name in self.joint_names}
        
    @property
    def _cameras_ft(self):
         features = {}
         for cam_key, cam_config in self.config.cameras.items():
             features[cam_key] = (cam_config.height, cam_config.width, 3)

             # 如果启用深度，添加深度特征（例如 RealSense）
             if getattr(cam_config, "use_depth", False):
                 features[f"{cam_key}_depth"] = (cam_config.height, cam_config.width,1)
                 
         return features

    @property
    def observation_features(self):
        return {**self._motors_ft, **self._cameras_ft}

    @property
    def action_features(self):
        return self._motors_ft
        
    @property
    def is_connected(self):
        return (self.left_bus.is_connected and self.right_bus.is_connected and
                all(cam.is_connected for cam in self.cameras.values()))
        
    def connect(self, calibrate=True):
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} 已连接")

        # ==================== 连接左臂 ====================
        logger.info("连接左臂...")
        self.left_bus.connect()

        # 建立左臂电机映射
        for i, name in enumerate(self.left_joint_names):
            if i < len(self.left_bus.motor_names):
                m_name = self.left_bus.motor_names[i]
                self.left_motor_map_inv[name] = m_name
                self.left_motor_map[m_name] = name
                logger.info(f"左臂：映射关节 '{name}' 到电机 '{m_name}'")

        # 初始化左臂目标位置
        try:
            current_pos = self.left_bus.robot.get_current_pos()
            if len(current_pos) == len(self.left_bus.target_positions):
                self.left_bus.target_positions = np.array(current_pos)
        except Exception as e:
            logger.warning(f"初始化左臂目标位置失败: {e}")

        # ==================== 连接右臂 ====================
        # 等待左臂串口稳定后再连接右臂，避免 CANboard Connection disconnected 错误
        time.sleep(2.0)
        logger.info("连接右臂...")
        self.right_bus.connect()

        # 建立右臂电机映射
        for i, name in enumerate(self.right_joint_names):
            if i < len(self.right_bus.motor_names):
                m_name = self.right_bus.motor_names[i]
                self.right_motor_map_inv[name] = m_name
                self.right_motor_map[m_name] = name
                logger.info(f"右臂：映射关节 '{name}' 到电机 '{m_name}'")

        # 初始化右臂目标位置
        try:
            current_pos = self.right_bus.robot.get_current_pos()
            if len(current_pos) == len(self.right_bus.target_positions):
                self.right_bus.target_positions = np.array(current_pos)
        except Exception as e:
            logger.warning(f"初始化右臂目标位置失败: {e}")

        # ==================== 连接相机 ====================
        try:
            for cam in self.cameras.values():
                cam.connect()
        except Exception as e:
            logger.error(f"连接相机失败: {e}")
            self.left_bus.disconnect()
            self.right_bus.disconnect()
            raise

        # ==================== 启动控制线程 ====================
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

        logger.info(f"{self} 已连接。")

    def disconnect(self):
        if not self.is_connected:
            return

        # 停止控制线程
        if self._thread:
            self._stop_event.set()
            self._thread.join(timeout=2.0)
            self._thread = None

        self.left_bus.disconnect()
        self.right_bus.disconnect()
        for cam in self.cameras.values():
            cam.disconnect()

    @property
    def is_calibrated(self):
        # Panthera 机器人默认已预校准或使用绝对编码器，无需校准
        return True

    def calibrate(self):
        # Panthera 无需操作
        logger.info(f"{self} 无需用户端校准。")
        pass

    def configure(self):
        # Panthera 无需操作
        pass

    def get_observation(self):
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接。")

        obs_dict = {}

        # ==================== 读取左臂数据 ====================
        left_motor_vals = self.left_bus.sync_read("Present_Position")
        for m_name, val in left_motor_vals.items():
            if m_name in self.left_motor_map:
                j_name = self.left_motor_map[m_name]
                obs_dict[f"left_{j_name}.pos"] = val

        # ==================== 读取右臂数据 ====================
        right_motor_vals = self.right_bus.sync_read("Present_Position")
        for m_name, val in right_motor_vals.items():
            if m_name in self.right_motor_map:
                j_name = self.right_motor_map[m_name]
                obs_dict[f"right_{j_name}.pos"] = val

        # ==================== 读取相机数据 ====================
        for cam_key, cam in self.cameras.items():
            # 读取相机帧的重试逻辑
            max_retries = 3
            frame = None
            for attempt in range(max_retries):
                try:
                    frame = cam.async_read()
                    break
                except TimeoutError:
                    if attempt == max_retries - 1:
                        logger.error(f"读取相机 {cam_key} 超时，已重试 {max_retries} 次。")
                        raise
                    time.sleep(0.005)
                except Exception as e:
                    logger.error(f"读取相机 {cam_key} 时出错: {e}")
                    raise e

            obs_dict[cam_key] = frame

            # 如果使用 RealSense，检查深度
            if isinstance(cam, RealSenseCamera) and getattr(cam, "use_depth", False):
                try:
                    depth_map = cam.read_depth()
                    if depth_map.ndim == 2:
                        depth_map = np.expand_dims(depth_map, axis=-1)
                    obs_dict[f"{cam_key}_depth"] = depth_map
                except Exception as e:
                    logger.warning(f"从相机 {cam_key} 读取深度失败: {e}")

        return obs_dict

    def send_action(self, action):
        self._last_action_time = time.time()

        # ==================== 示教模式处理 ====================
        if self.teaching_mode:
            # 示教模式由 _control_loop 以 200Hz 处理，这里只记录时间戳
            self._last_action_time = time.time()
            return action

        # ==================== 正常控制模式 ====================
        # 分离左臂和右臂的动作
        left_action = {}
        right_action = {}

        for k, v in action.items():
            if k.startswith("left_") and k.endswith(".pos"):
                # 左臂动作：去掉 left_ 前缀
                joint_name = k[5:-4]  # 去掉 "left_" 和 ".pos"
                left_action[joint_name] = v
            elif k.startswith("right_") and k.endswith(".pos"):
                # 右臂动作：去掉 right_ 前缀
                joint_name = k[6:-4]  # 去掉 "right_" 和 ".pos"
                right_action[joint_name] = v

        # 发送左臂动作
        self._send_arm_action(self.left_bus, self.left_motor_map_inv, left_action, "左臂")
        # 发送右臂动作
        self._send_arm_action(self.right_bus, self.right_motor_map_inv, right_action, "右臂")

        return action

    def _send_teaching_mode_command(self, bus, hold_pos=None):
        """发送示教模式命令（重力补偿 + 小刚度保持位置）
        hold_pos: 固定目标位置。拖动时传 None 用当前位置，静止时传捕获的位置防止下垂。
        """
        robot = bus.robot
        all_motors = robot.Motors
        total_motors = len(all_motors)

        try:
            current_pos = robot.get_current_pos()
            tau_gravity = robot.get_Gravity()
            tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])

            if len(tau_gravity) > len(tau_limit):
                pad_width = len(tau_gravity) - len(tau_limit)
                tau_limit = np.append(tau_limit, [5.0] * pad_width)

            tau_arm = np.clip(tau_gravity, -tau_limit, tau_limit)

            # 目标位置：有 hold_pos 时用固定位置（防下垂），否则跟随当前位置（允许拖动）
            target_pos = hold_pos if hold_pos is not None else current_pos

            teach_kp = [0.5, 1.0, 1.0, 0.5, 0.3, 0.3]
            teach_kd = [0.05, 0.1, 0.1, 0.05, 0.03, 0.03]
            for i in range(min(len(tau_arm), total_motors)):
                pos = target_pos[i] if i < len(target_pos) else 0.0
                kp_i = teach_kp[i] if i < len(teach_kp) else 0.3
                kd_i = teach_kd[i] if i < len(teach_kd) else 0.03
                robot.Motors[i].pos_vel_tqe_kp_kd(pos, 0.0, tau_arm[i], kp_i, kd_i)

            # 夹爪保持在1.6位置（使用很小的刚度）
            if total_motors > len(tau_arm):
                gripper_target = 1.6
                for i in range(len(tau_arm), total_motors):
                    robot.Motors[i].pos_vel_tqe_kp_kd(gripper_target, 0.0, 0.0, 0.3, 0.05)

            robot.motor_send_cmd()

        except Exception as e:
            logger.error(f"示教模式重力补偿失败: {e}")

    def _send_arm_action(self, bus, motor_map_inv, arm_action, arm_name):
        """发送单条臂的动作命令"""
        robot = bus.robot
        all_motors = robot.Motors
        total_motors = len(all_motors)

        # 使用现有目标位置作为基准
        if len(bus.target_positions) < total_motors:
            target_pos = list(bus.target_positions) + [0.0] * (total_motors - len(bus.target_positions))
        else:
            target_pos = list(bus.target_positions)

        target_vel = [0.0] * total_motors

        # 计算重力补偿
        try:
            tau_gravity = robot.get_Gravity()
            tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])

            if len(tau_gravity) > len(tau_limit):
                pad_width = len(tau_gravity) - len(tau_limit)
                tau_limit = np.append(tau_limit, [5.0] * pad_width)
            elif len(tau_gravity) < len(tau_limit):
                tau_limit = tau_limit[:len(tau_gravity)]

            tau_arm = np.clip(tau_gravity, -tau_limit, tau_limit)
            target_tqe = list(tau_arm)
            if len(target_tqe) < total_motors:
                target_tqe.extend([0.0] * (total_motors - len(target_tqe)))
        except Exception as e:
            logger.warning(f"{arm_name} 重力补偿计算失败: {e}")
            target_tqe = [0.0] * total_motors

        # Kp, Kd 默认值
        kp_defaults = [10.0, 21.0, 21.0, 16.0, 13.0, 1.0, 4.0]
        kd_defaults = [1.0, 2.0, 2.0, 0.9, 0.8, 0.1, 0.4]

        kp = [0.0] * total_motors
        kd = [0.0] * total_motors

        for i in range(total_motors):
            if i < len(kp_defaults):
                kp[i] = kp_defaults[i]
                kd[i] = kd_defaults[i]
            else:
                kp[i] = 1.0
                kd[i] = 0.1

        # 映射动作到目标位置
        for joint_name, pos_value in arm_action.items():
            if joint_name in motor_map_inv:
                m_name = motor_map_inv[joint_name]
                if m_name in bus.motor_names:
                    idx = bus.motor_names.index(m_name)
                    if idx < total_motors:
                        target_pos[idx] = pos_value

        # 更新总线缓冲区
        bus.target_positions = np.array(target_pos)

        # 发送命令到所有电机
        try:
            for i in range(total_motors):
                robot.Motors[i].pos_vel_tqe_kp_kd(
                    target_pos[i],
                    target_vel[i],
                    target_tqe[i],
                    kp[i],
                    kd[i]
                )
            robot.motor_send_cmd()
        except Exception as e:
            logger.error(f"{arm_name} 发送动作失败: {e}")

    def _control_loop(self):
        """双臂重力补偿与状态更新后台循环。"""
        logger.info("启动双臂重力补偿循环...")

        # 左臂和右臂的机器人实例
        left_robot = self.left_bus.robot
        right_robot = self.right_bus.robot

        left_motors = left_robot.Motors
        right_motors = right_robot.Motors

        left_total_motors = len(left_motors)
        right_total_motors = len(right_motors)

        # 力矩限制
        tau_limit_base = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])

        # 位置保持增益
        hold_kp = [4.0, 10.0, 10.0, 2.0, 2.0, 1.0, 3.0]
        hold_kd = [0.5, 0.8, 0.8, 0.2, 0.2, 0.1, 0.3]

        # 进入位置保持模式时记录当前位置
        left_hold_position = None
        right_hold_position = None
        left_teach_hold_pos = None
        right_teach_hold_pos = None

        while not self._stop_event.is_set():
            try:
                if self.teaching_mode:
                    # ==================== 示教模式：200Hz 重力补偿，不依赖 send_action ====================
                    # 第一次进入时捕获 hold position，之后固定不变（防止下垂正反馈）
                    if left_teach_hold_pos is None:
                        left_teach_hold_pos = list(left_robot.get_current_pos())
                        if len(left_teach_hold_pos) < left_total_motors:
                            left_teach_hold_pos.extend([0.0] * (left_total_motors - len(left_teach_hold_pos)))
                    if right_teach_hold_pos is None:
                        right_teach_hold_pos = list(right_robot.get_current_pos())
                        if len(right_teach_hold_pos) < right_total_motors:
                            right_teach_hold_pos.extend([0.0] * (right_total_motors - len(right_teach_hold_pos)))

                    self._send_teaching_mode_command(self.left_bus, left_teach_hold_pos)
                    self._send_teaching_mode_command(self.right_bus, right_teach_hold_pos)
                    left_hold_position = None
                    right_hold_position = None

                # 仅在近期无外部动作指令时执行位置保持
                elif time.time() - self._last_action_time > 0.5:
                    # 首次进入保持模式时捕获当前位置（修复：避免 None 传入 bug）
                    if left_hold_position is None:
                        left_hold_position = list(left_robot.get_current_pos())
                        if len(left_hold_position) < left_total_motors:
                            left_hold_position.extend([0.0] * (left_total_motors - len(left_hold_position)))

                    if right_hold_position is None:
                        right_hold_position = list(right_robot.get_current_pos())
                        if len(right_hold_position) < right_total_motors:
                            right_hold_position.extend([0.0] * (right_total_motors - len(right_hold_position)))

                    # ==================== 左臂控制 ====================
                    self._control_single_arm(
                        left_robot, left_total_motors, tau_limit_base,
                        hold_kp, hold_kd, left_hold_position, "左臂"
                    )

                    # ==================== 右臂控制 ====================
                    self._control_single_arm(
                        right_robot, right_total_motors, tau_limit_base,
                        hold_kp, hold_kd, right_hold_position, "右臂"
                    )

                else:
                    # 接收到主动控制指令时重置保持位置
                    if left_hold_position is not None or right_hold_position is not None:
                        left_hold_position = None
                        right_hold_position = None
                        logger.info("退出位置保持模式")

                # 循环休眠（200Hz）
                time.sleep(0.005)

            except Exception as e:
                logger.error(f"控制循环发生错误: {e}")
                time.sleep(0.1)

        # 清理：对双臂所有电机发送零力矩指令
        try:
            for i in range(left_total_motors):
                left_robot.Motors[i].pos_vel_tqe_kp_kd(0, 0, 0, 0, 0)
            left_robot.motor_send_cmd()

            for i in range(right_total_motors):
                right_robot.Motors[i].pos_vel_tqe_kp_kd(0, 0, 0, 0, 0)
            right_robot.motor_send_cmd()
        except:
            pass

        logger.info("双臂重力补偿循环已停止。")

    def _control_single_arm(self, robot, total_motors, tau_limit_base, hold_kp, hold_kd, hold_position, arm_name):
        """控制单条臂的重力补偿和位置保持"""
        try:
            current_pos = robot.get_current_pos()
            vel = robot.get_current_vel()

            target_vel = [0.0] * total_motors

            # 计算重力和摩擦补偿
            tau_gravity = robot.get_Gravity()
            tau_friction = robot.get_friction_compensation(
                vel=vel,
                Fc=self.fc,
                Fv=self.fv,
                vel_threshold=self.vel_threshold
            )

            tau_total_arm = tau_gravity + tau_friction

            # 截断力矩
            tau_limit = tau_limit_base
            if len(tau_total_arm) != len(tau_limit):
                if len(tau_total_arm) > len(tau_limit):
                    tau_limit = np.append(tau_limit, [5.0] * (len(tau_total_arm) - len(tau_limit)))
                else:
                    tau_limit = tau_limit[:len(tau_total_arm)]

            tau_total_arm = np.clip(tau_total_arm, -tau_limit, tau_limit)

            # 构建完整力矩数组
            tau_final = list(tau_total_arm)
            if len(tau_final) < total_motors:
                tau_final.extend([0.0] * (total_motors - len(tau_final)))

            # 确保保持增益数组长度正确
            kp = hold_kp[:total_motors] if len(hold_kp) >= total_motors else hold_kp + [1.0] * (total_motors - len(hold_kp))
            kd = hold_kd[:total_motors] if len(hold_kd) >= total_motors else hold_kd + [0.1] * (total_motors - len(hold_kd))

            # 发送带重力补偿的位置保持命令
            for i in range(total_motors):
                robot.Motors[i].pos_vel_tqe_kp_kd(
                    hold_position[i],
                    target_vel[i],
                    tau_final[i],
                    kp[i],
                    kd[i]
                )
            robot.motor_send_cmd()

        except Exception as e:
            pass  # 静默忽略控制循环中的错误

    # ==================== 新增：初始位置控制方法 ====================
    def move_to_initial_position(self, duration_s=5.0):
        """
        平滑移动双臂到固定的初始位置（零位抬起来一点）
        使用位置速度模式（pos_vel_MAXtqe）

        Args:
            duration_s: 移动持续时间（秒），默认5秒
        """
        # 固定的初始位置
        INITIAL_POSITION = [0.0,1.57, 1.57, 0.0, 0.0, 0.0, 1.6]

        logger.info(f"双臂平滑移动到初始位置: {INITIAL_POSITION} (耗时 {duration_s}秒)")

        # 临时禁用示教模式
        was_teaching_mode = self.teaching_mode
        if was_teaching_mode:
            self.teaching_mode = False
            logger.info("临时禁用示教模式以移动到初始位置")

        # 临时停止控制线程，避免与移动命令冲突
        was_running = self._thread is not None and self._thread.is_alive()
        if was_running:
            logger.info("临时停止控制线程以移动到初始位置")
            self._stop_event.set()
            self._thread.join(timeout=2.0)
            self._stop_event.clear()

        # 获取左臂和右臂的当前位置
        left_robot = self.left_bus.robot
        right_robot = self.right_bus.robot

        left_start_pos = left_robot.get_current_pos()
        right_start_pos = right_robot.get_current_pos()

        # 扩展到包含夹爪
        if len(left_start_pos) < len(INITIAL_POSITION):
            try:
                gripper_pos = left_robot.get_current_pos_gripper()
                left_start_pos = np.append(left_start_pos, gripper_pos)
            except:
                left_start_pos = np.append(left_start_pos, 1.6)

        if len(right_start_pos) < len(INITIAL_POSITION):
            try:
                gripper_pos = right_robot.get_current_pos_gripper()
                right_start_pos = np.append(right_start_pos, gripper_pos)
            except:
                right_start_pos = np.append(right_start_pos, 1.6)

        # 平滑插值移动（使用位置速度模式）
        steps = int(duration_s * 50)  # 50Hz
        left_prev_pos = left_start_pos.copy()
        right_prev_pos = right_start_pos.copy()

        for i in range(steps):
            alpha = (i + 1) / steps
            alpha_smooth = 3 * alpha**2 - 2 * alpha**3  # 平滑插值函数

            # 计算左臂和右臂的目标位置
            left_target_pos = [(1 - alpha_smooth) * s + alpha_smooth * t
                              for s, t in zip(left_start_pos, INITIAL_POSITION)]
            right_target_pos = [(1 - alpha_smooth) * s + alpha_smooth * t
                               for s, t in zip(right_start_pos, INITIAL_POSITION)]

            # 计算目标速度
            dt = 0.02  # 50Hz
            left_target_vel = [(left_target_pos[j] - left_prev_pos[j]) / dt for j in range(len(left_target_pos))]
            right_target_vel = [(right_target_pos[j] - right_prev_pos[j]) / dt for j in range(len(right_target_pos))]

            left_prev_pos = left_target_pos.copy()
            right_prev_pos = right_target_pos.copy()

            # 使用位置速度模式发送命令
            max_torque = [30.0, 30.0, 30.0, 15.0, 5.0, 5.0]  # 最大力矩限制

            # 左臂前6个关节
            for j in range(6):
                left_robot.Motors[j].pos_vel_MAXtqe(left_target_pos[j], left_target_vel[j], max_torque[j])
            # 左臂夹爪
            if len(left_target_pos) > 6:
                left_robot.Motors[6].pos_vel_MAXtqe(left_target_pos[6], left_target_vel[6] if len(left_target_vel) > 6 else 0.0, 5.0)
            left_robot.motor_send_cmd()

            # 右臂前6个关节
            for j in range(6):
                right_robot.Motors[j].pos_vel_MAXtqe(right_target_pos[j], right_target_vel[j], max_torque[j])
            # 右臂夹爪
            if len(right_target_pos) > 6:
                right_robot.Motors[6].pos_vel_MAXtqe(right_target_pos[6], right_target_vel[6] if len(right_target_vel) > 6 else 0.0, 5.0)
            right_robot.motor_send_cmd()

            time.sleep(0.02)  # 50Hz

        # 更新 bus.target_positions 为初始位置
        self.left_bus.target_positions = np.array(INITIAL_POSITION[:len(self.left_bus.target_positions)])
        self.right_bus.target_positions = np.array(INITIAL_POSITION[:len(self.right_bus.target_positions)])

        # 恢复控制线程
        if was_running:
            self._thread = threading.Thread(target=self._control_loop, daemon=True)
            self._thread.start()

        # 恢复示教模式
        if was_teaching_mode:
            self.teaching_mode = True
            logger.info("✓ 双臂已到达初始位置，重新启用示教模式")
        else:
            logger.info("✓ 双臂已到达初始位置")

    def get_initial_position(self):
        """
        获取固定的初始位置

        Returns:
            dict: 初始位置的action字典（包含左右臂）
        """
        INITIAL_POSITION = [0.0, 1.57, 1.57, 0.0, 0.0, 0.0, 1.6]

        action = {}
        # 左臂
        for i, name in enumerate(self.left_joint_names):
            if i < len(INITIAL_POSITION):
                action[f"left_{name}.pos"] = INITIAL_POSITION[i]

        # 右臂
        for i, name in enumerate(self.right_joint_names):
            if i < len(INITIAL_POSITION):
                action[f"right_{name}.pos"] = INITIAL_POSITION[i]

        return action
    # ==================== 新增结束 ====================

    # ==================== 新增：示教模式控制方法 ====================
    def enable_teaching_mode(self):
        """
        启用示教模式：机器人只有重力补偿，可以被手动移动
        用于手动示教数据采集
        """
        self.teaching_mode = True
        logger.info("✓ 示教模式已启用：机器人可以被手动移动")

    def disable_teaching_mode(self):
        """
        禁用示教模式：恢复正常的 PD 控制模式
        """
        self.teaching_mode = False
        logger.info("✓ 示教模式已禁用：恢复正常控制")
    # ==================== 新增结束 ====================
