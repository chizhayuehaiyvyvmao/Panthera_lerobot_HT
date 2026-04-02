import numpy as np
import yaml
import os
import sys
import logging
import time
import threading
from functools import cached_property
from dataclasses import dataclass, field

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
    - D435I (408322072614) -> 顶部俯视
    - D435 (335222076820) -> 侧视
    """
    try:
        available_cameras = RealSenseCamera.find_cameras()
        cameras = {}

        if available_cameras:
            found_serials = [c["id"] for c in available_cameras]
            logger.info(f"Found RealSense cameras: {found_serials}")

            # 已知相机序列号
            d405_right = "352122273105"  # 右臂手腕
            d405_left = "352122272797"   # 左臂手腕
            d435_top = "408322072614"    # 顶部俯视
            d435_side = "335222076820"   # 侧视

            # 检测已连接的相机
            has_right = d405_right in found_serials
            has_left = d405_left in found_serials
            has_top = d435_top in found_serials
            has_side = d435_side in found_serials

            camera_map = {}

            # 根据检测到的相机组合决定配置模式
            if has_left and has_right and has_top and has_side:
                # 双臂+顶部+侧视模式（4相机）
                logger.info("检测到4个相机，配置为双臂+顶部+侧视模式")
                camera_map = {
                    d405_right: "right_wrist",
                    d405_left: "left_wrist",
                    d435_top: "top",
                    d435_side: "side"
                }
            elif has_left and has_right and has_top:
                # 双臂+顶部模式
                logger.info("检测到3个相机，配置为双臂+顶部模式")
                camera_map = {
                    d405_right: "right_wrist",
                    d405_left: "left_wrist",
                    d435_top: "top"
                }
            elif has_left and has_right and has_side:
                # 双臂+侧视模式
                logger.info("检测到3个相机，配置为双臂+侧视模式")
                camera_map = {
                    d405_right: "right_wrist",
                    d405_left: "left_wrist",
                    d435_side: "side"
                }
            elif has_left and has_right:
                # 双臂模式
                logger.info("检测到2个D405相机，配置为双臂模式")
                camera_map = {
                    d405_right: "right_wrist",
                    d405_left: "left_wrist"
                }
            elif (has_right or has_left) and has_top and has_side:
                # 单臂+顶部+侧视模式
                logger.info("检测到1个D405、1个D435I和1个D435，配置为单臂+顶部+侧视模式")
                wrist_serial = d405_right if has_right else d405_left
                camera_map = {
                    wrist_serial: "wrist",
                    d435_top: "top",
                    d435_side: "side"
                }
            elif (has_right or has_left) and has_top:
                # 单臂+顶部模式
                logger.info("检测到1个D405和1个D435，配置为单臂+顶部模式")
                wrist_serial = d405_right if has_right else d405_left
                camera_map = {
                    wrist_serial: "wrist",
                    d435_top: "top"
                }
            elif (has_right or has_left) and has_side:
                # 单臂+侧视模式
                logger.info("检测到1个D405和1个D435，配置为单臂+侧视模式")
                wrist_serial = d405_right if has_right else d405_left
                camera_map = {
                    wrist_serial: "wrist",
                    d435_side: "side"
                }
            elif has_right or has_left:
                # 单臂模式
                logger.info("检测到1个D405相机，配置为单臂模式")
                wrist_serial = d405_right if has_right else d405_left
                camera_map = {wrist_serial: "wrist"}
            elif has_top:
                # 仅顶部相机
                logger.info("仅检测到D435顶部相机")
                camera_map = {d435_top: "top"}
            else:
                # 没有检测到已知相机
                logger.warning("未检测到已知的相机，使用第一个可用相机")
                if found_serials:
                    camera_map = {found_serials[0]: "wrist"}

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
        logger.warning(f"Failed to auto-detect RealSense cameras: {e}")

    # Fallback：默认单臂配置
    logger.info("使用默认单臂配置")
    return {
        "wrist": RealSenseCameraConfig(
            serial_number_or_name="352122273105",
            fps=30,
            width=640,
            height=480,
            color_mode=ColorMode.RGB,
            use_depth=False,
            rotation=Cv2Rotation.NO_ROTATION
        )
    }

@RobotConfig.register_subclass("panthera_follower")
@dataclass
class PantheraFollowerConfig(RobotConfig):
    # Path to the Panthera specific config file (e.g. Follower.yaml)
    # Can be absolute or relative to project root
    param_path: str = "robot_param/Follower.yaml"
    cameras: dict[str, CameraConfig] = field(default_factory=default_cameras_factory)

class PantheraFollower(Robot):
    """
    Panthera Follower Robot implementation.
    """
    config_class = PantheraFollowerConfig
    name = "panthera_follower"

    def __init__(self, config):
        super().__init__(config)
        self.config = config

        # Resolve param path
        param_path = config.param_path
        if not os.path.isabs(param_path):
            if not os.path.exists(param_path):
                 # Try to find in Panthera SDK directory
                 # __file__ is the current file path
                 curr_file = os.path.abspath(__file__)
                 # Go up 5 levels: panthera_follower.py -> lerobot_robot_panthera -> src -> Panthera-HT_robot_lerobot -> Panthera-HT_lerobot -> Panthera-HT_LeRobot
                 panthera_ht_lerobot = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(curr_file)))))
                 # Now go to Panthera-HT_SDK/panthera_python
                 panthera_sdk_path = os.path.join(panthera_ht_lerobot, "Panthera-HT_SDK", "panthera_python", param_path)
                 logger.info(f"Looking for config at: {panthera_sdk_path}")
                 if os.path.exists(panthera_sdk_path):
                     param_path = panthera_sdk_path
                     logger.info(f"Found config at: {param_path}")
                 else:
                     logger.warning(f"Config not found at: {panthera_sdk_path}")
        
        self.bus = PantheraMotorsBus(param_path)
        
        # Load config to determine features (joint names)
        self.joint_names = []
        try:
            with open(param_path, 'r', encoding='utf-8') as f:
                robot_yaml = yaml.safe_load(f)
                self.joint_names = robot_yaml.get('kinematics', {}).get('joint_names', [])
        except Exception as e:
            logger.error(f"Failed to load robot config from {param_path}: {e}")
            
        if not self.joint_names:
             logger.warning("No joint names found in config, defaulting to motor_0..N if connected")
             pass

        # ============================== 预先添加夹爪 ==============================
        # 在 action_features 被调用之前就添加夹爪，确保数据集特征包含夹爪
        if len(self.joint_names) == 6:  # 如果只有 6 个关节，预先添加夹爪
            self.joint_names.append("gripper")
            logger.info("预先添加夹爪到 joint_names，确保 action_features 包含夹爪")

        self.cameras = make_cameras_from_configs(config.cameras)
        
        self.motor_map_inv = {} 
        self.motor_map = {} 
        
        # Initialize threading and state variables
        self._thread = None
        self._stop_event = threading.Event()
        self._obs_lock = threading.Lock()
        self._latest_motor_pos = None
        self._last_action_time = 0.0
        
        # Friction compensation parameters (defaults matching Leader)
        self.fc = getattr(config, "fc", (0.2, 0.15, 0.15, 0.15, 0.04, 0.04))
        self.fv = getattr(config, "fv", (0.06, 0.06, 0.06, 0.03, 0.02, 0.02))
        self.vel_threshold = getattr(config, "vel_threshold", 0.02)

        # ==================== 新增：示教模式标志 ====================
        # 示教模式：机器人只有重力补偿，可以被手动移动用于数据采集
        self.teaching_mode = False
        # ==================== 新增结束 ====================

    @property
    def _motors_ft(self):
        return {f"{name}.pos": float for name in self.joint_names}
        
    @property
    def _cameras_ft(self):
         features = {}
         for cam_key, cam_config in self.config.cameras.items():
             features[cam_key] = (cam_config.height, cam_config.width, 3)
             
             # Add depth feature if enabled (e.g. for RealSense)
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
        return self.bus.is_connected and all(cam.is_connected for cam in self.cameras.values())
        
    def connect(self, calibrate=True):
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")
            
        self.bus.connect()
        
        # Verify motor count matches joint names
        if len(self.bus.htr_motors) < len(self.joint_names):
             logger.warning(f"Found {len(self.bus.htr_motors)} motors, but expected {len(self.joint_names)} joints.")
        
        # Map motor names (motor_0, ...) to joint names (joint1, ...)
        self.motor_map_inv = {}
        self.motor_map = {}

        # 建立电机与关节的映射关系（包括夹爪）
        for i, name in enumerate(self.joint_names):
            if i < len(self.bus.motor_names):
                m_name = self.bus.motor_names[i]
                self.motor_map_inv[name] = m_name
                self.motor_map[m_name] = name
                logger.info(f"映射关节 '{name}' 到电机 '{m_name}'")

        # 检查夹爪映射是否成功
        if "gripper" in self.joint_names:
            if "gripper" in self.motor_map_inv:
                logger.info(f"夹爪映射成功: gripper -> {self.motor_map_inv['gripper']}")
            else:
                logger.warning("夹爪在 joint_names 中，但未能映射到电机")

        # Connect cameras with error handling
        try:
            for cam in self.cameras.values():
                cam.connect()
        except Exception as e:
            # If camera connection fails, disconnect bus before raising
            logger.error(f"Failed to connect cameras: {e}")
            self.bus.disconnect()
            raise

        # Initialize target_positions to current state to avoid jumps
        try:
             current_pos = self.bus.robot.get_current_pos()
             if len(current_pos) == len(self.bus.target_positions):
                 self.bus.target_positions = np.array(current_pos)
        except Exception as e:
             logger.warning(f"Failed to initialize target positions: {e}")

        # Start gravity compensation thread
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

        logger.info(f"{self} connected.")

    def disconnect(self):
        if not self.is_connected:
            return

        # 断开前先回零位
        try:
            logger.info("断开连接前回零位...")
            self.move_to_zero_position(duration_s=5.0)
        except Exception as e:
            logger.warning(f"回零位失败: {e}")

        # Stop thread
        if self._thread:
            self._stop_event.set()
            self._thread.join(timeout=2.0)
            self._thread = None

        self.bus.disconnect()
        for cam in self.cameras.values():
            cam.disconnect()

    @property
    def is_calibrated(self):
        # Panthera robots are assumed to be pre-calibrated or have absolute encoders
        return True

    def calibrate(self):
        # No-op for Panthera
        logger.info(f"{self} does not require user-side calibration.")
        pass

    def configure(self):
        # No-op for Panthera
        pass

    def get_observation(self):
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
            
        motor_vals = self.bus.sync_read("Present_Position")
        
        obs_dict = {}
        for m_name, val in motor_vals.items():
            if m_name in self.motor_map:
                j_name = self.motor_map[m_name]
                obs_dict[f"{j_name}.pos"] = val
                
        for cam_key, cam in self.cameras.items():
            # Retry logic for async_read
            max_retries = 3
            frame = None
            for attempt in range(max_retries):
                try:
                    frame = cam.async_read()
                    break
                except TimeoutError:
                    if attempt == max_retries - 1:
                        logger.error(f"Timeout reading from {cam_key} after {max_retries} attempts.")
                        raise
                    # logger.warning(f"Timeout reading from {cam_key}, retrying ({attempt + 1}/{max_retries})...")
                    time.sleep(0.005) # Short wait before retry
                except Exception as e:
                    logger.error(f"Error reading from {cam_key}: {e}")
                    raise e
            
            obs_dict[cam_key] = frame
            
            # Check for depth if using RealSense
            if isinstance(cam, RealSenseCamera) and getattr(cam, "use_depth", False):
                try:
                    # RealSense depth read is synchronous
                    depth_map = cam.read_depth()
                    # Add channel dimension (H, W) -> (H, W, 1)
                    if depth_map.ndim == 2:
                        depth_map = np.expand_dims(depth_map, axis=-1)
                    obs_dict[f"{cam_key}_depth"] = depth_map
                except Exception as e:
                    logger.warning(f"Failed to read depth from {cam_key}: {e}")
            
        return obs_dict

    def send_action(self, action):
        self._last_action_time = time.time()

        # ==================== 新增：示教模式处理 ====================
        # 如果是示教模式，只发送重力补偿，让机器人可以被手动移动
        if self.teaching_mode:
            robot = self.bus.robot
            all_motors = robot.Motors
            total_motors = len(all_motors)

            try:
                # 获取当前位置
                current_pos = robot.get_current_pos()

                # 计算重力补偿力矩
                tau_gravity = robot.get_Gravity()
                tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])

                # 处理维度不匹配
                if len(tau_gravity) > len(tau_limit):
                    pad_width = len(tau_gravity) - len(tau_limit)
                    tau_limit = np.append(tau_limit, [5.0] * pad_width)

                # 限制力矩
                tau_arm = np.clip(tau_gravity, -tau_limit, tau_limit)

                # 发送命令：保持当前位置，零速度，只有重力补偿，零刚度零阻尼
                for i in range(min(len(tau_arm), total_motors)):
                    pos = current_pos[i] if i < len(current_pos) else 0.0
                    robot.Motors[i].pos_vel_tqe_kp_kd(
                        pos,  # 保持当前位置
                        0.0,  # 零速度
                        tau_arm[i],  # 重力补偿力矩
                        0.0,  # 零刚度（不抵抗外力）
                        0.0   # 零阻尼
                    )

                # 夹爪保持在1.6位置（使用很小的刚度，方便手动夹紧）
                if total_motors > len(tau_arm):
                    # 固定保持在1.6位置，但使用很小的刚度，方便手动夹取
                    gripper_target = 1.6
                    for i in range(len(tau_arm), total_motors):
                        robot.Motors[i].pos_vel_tqe_kp_kd(
                            gripper_target,  # 固定1.6位置
                            0.0, 0.0, 0.3, 0.05  # 降低刚度，更容易手动夹紧
                        )

                robot.motor_send_cmd()

            except Exception as e:
                logger.error(f"示教模式重力补偿失败: {e}")

            return action
        # ==================== 新增结束 ====================

        # 原有代码：正常控制模式
        # Prepare full motor command arrays
        robot = self.bus.robot
        all_motors = robot.Motors
        total_motors = len(all_motors)

        # Use existing target positions as baseline to avoid jumping unactuated motors
        # Ensure target_pos has enough elements for all motors
        if len(self.bus.target_positions) < total_motors:
             # Should not happen if bus initialized correctly, but safety first
             target_pos = list(self.bus.target_positions) + [0.0] * (total_motors - len(self.bus.target_positions))
        else:
             target_pos = list(self.bus.target_positions)

        target_vel = [0.0] * total_motors

        # Calculate Follower Gravity for Feedforward Torque
        try:
            tau_gravity = robot.get_Gravity() # Returns 6 values for arm

            # Torque limits
            tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])
            # Handle dimension mismatch for arm
            if len(tau_gravity) > len(tau_limit):
                pad_width = len(tau_gravity) - len(tau_limit)
                tau_limit = np.append(tau_limit, [5.0] * pad_width)
            elif len(tau_gravity) < len(tau_limit):
                tau_limit = tau_limit[:len(tau_gravity)]

            tau_arm = np.clip(tau_gravity, -tau_limit, tau_limit)

            # Construct full torque array (Arm + Gripper 0.0)
            target_tqe = list(tau_arm)
            if len(target_tqe) < total_motors:
                target_tqe.extend([0.0] * (total_motors - len(target_tqe)))

        except Exception as e:
            logger.warning(f"Failed to get gravity for compensation: {e}")
            target_tqe = [0.0] * total_motors

        # Kp, Kd defaults (Arm + Gripper)
        # Added stiff gains for gripper at index 6
        # Original values (保留备份):
        # kp_defaults = [10.0, 21.0, 21.0, 16.0, 13.0, 1.0, 4.0]
        # kd_defaults = [1.0, 2.0, 2.0, 0.9, 0.8, 0.1, 0.4]
        # Increased by ~10-15% for slightly more force:
        kp_defaults = [11.0, 23.0, 23.0, 18.0, 15.0, 1.2, 4.5]
        kd_defaults = [1.1, 2.2, 2.2, 1.0, 0.9, 0.12, 0.45]

        kp = [0.0] * total_motors
        kd = [0.0] * total_motors

        for i in range(total_motors):
            if i < len(kp_defaults):
                kp[i] = kp_defaults[i]
                kd[i] = kd_defaults[i]
            else:
                # Fallback for extra motors
                kp[i] = 1.0
                kd[i] = 0.1

        # Map action to target_pos
        for k, v in action.items():
            if k.endswith(".pos"):
                j_name = k[:-4]
                if j_name in self.motor_map_inv:
                    m_name = self.motor_map_inv[j_name]
                    # Find index
                    if m_name in self.bus.motor_names:
                        idx = self.bus.motor_names.index(m_name)
                        if idx < total_motors:
                            target_pos[idx] = v

        # Update bus buffer for consistency
        self.bus.target_positions = np.array(target_pos)

        # Send explicit command to all motors (including gripper)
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
            logger.error(f"Failed to send action: {e}")

        return action

    def _control_loop(self):
        """Background loop for gravity compensation and state update."""
        logger.info("Starting gravity compensation loop...")

        robot = self.bus.robot
        all_motors = robot.Motors
        total_motors = len(all_motors)

        # Torque limits
        tau_limit_base = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])

        # Position hold gains (based on working PD controller)
        hold_kp = [4.0, 10.0, 10.0, 2.0, 2.0, 1.0, 3.0]  # Last value for gripper
        hold_kd = [0.5, 0.8, 0.8, 0.2, 0.2, 0.1, 0.3]    # Last value for gripper

        # Ensure arrays have correct length
        if len(hold_kp) < total_motors:
            hold_kp.extend([1.0] * (total_motors - len(hold_kp)))
        if len(hold_kd) < total_motors:
            hold_kd.extend([0.1] * (total_motors - len(hold_kd)))

        # Track position when entering hold mode
        hold_position = None

        while not self._stop_event.is_set():
            try:
                # Only apply if no external action has been sent recently (e.g. > 0.5s)
                if time.time() - self._last_action_time > 0.5:
                    # Get current state
                    current_pos = robot.get_current_pos()
                    vel = robot.get_current_vel()

                    # Capture hold position when first entering hold mode
                    if hold_position is None:
                        hold_position = list(current_pos)
                        if len(hold_position) < total_motors:
                            hold_position.extend([0.0] * (total_motors - len(hold_position)))
                        logger.info("进入位置保持模式，保持当前位置")

                    target_vel = [0.0] * total_motors

                    try:
                        tau_gravity = robot.get_Gravity() # Arm gravity
                        tau_friction = robot.get_friction_compensation(
                            vel=vel,
                            Fc=self.fc,
                            Fv=self.fv,
                            vel_threshold=self.vel_threshold
                        )

                        tau_total_arm = tau_gravity + tau_friction

                        # Clip torque
                        tau_limit = tau_limit_base
                        if len(tau_total_arm) != len(tau_limit):
                             if len(tau_total_arm) > len(tau_limit):
                                  tau_limit = np.append(tau_limit, [5.0] * (len(tau_total_arm) - len(tau_limit)))
                             else:
                                  tau_limit = tau_limit[:len(tau_total_arm)]

                        tau_total_arm = np.clip(tau_total_arm, -tau_limit, tau_limit)

                        # Construct full torque array
                        tau_final = list(tau_total_arm)
                        # Pad for gripper (zero torque)
                        if len(tau_final) < total_motors:
                            tau_final.extend([0.0] * (total_motors - len(tau_final)))

                        # Send position hold command with gravity compensation
                        for i in range(total_motors):
                            robot.Motors[i].pos_vel_tqe_kp_kd(
                                hold_position[i],  # Hold captured position
                                target_vel[i],
                                tau_final[i],      # With gravity compensation
                                hold_kp[i],        # Position gain for stability
                                hold_kd[i]         # Damping for stability
                            )
                        robot.motor_send_cmd()

                    except Exception as e:
                        # logger.warning(f"Control loop calculation error: {e}")
                        pass
                else:
                    # Reset hold position when actively controlled
                    if hold_position is not None:
                        hold_position = None
                        logger.info("退出位置保持模式")

                # Sleep (200Hz)
                time.sleep(0.005)

            except Exception as e:
                logger.error(f"Error in control loop: {e}")
                time.sleep(0.1)

        # Cleanup: zero torque
        try:
            for i in range(total_motors):
                robot.Motors[i].pos_vel_tqe_kp_kd(0, 0, 0, 0, 0)
            robot.motor_send_cmd()
        except:
            pass

    # ==================== 新增：初始位置控制方法 ====================
    def move_to_initial_position(self, duration_s=5.0):
        """
        平滑移动到固定的初始位置（零位抬起来一点）
        使用位置速度模式（pos_vel_MAXtqe）

        Args:
            duration_s: 移动持续时间（秒），默认5秒
        """
        # 固定的初始位置
        INITIAL_POSITION = [0.0, 1.57, 1.57, -1.57, 0.0, 0.0, 1.6]

        logger.info(f"平滑移动到初始位置: {INITIAL_POSITION} (耗时 {duration_s}秒)")

        # ==================== 临时禁用示教模式 ====================
        was_teaching_mode = self.teaching_mode
        if was_teaching_mode:
            self.teaching_mode = False
            logger.info("临时禁用示教模式以移动到初始位置")
        # ==================== 禁用结束 ====================

        # ==================== 临时停止控制线程 ====================
        was_running = self._thread is not None and self._thread.is_alive()
        if was_running:
            logger.info("临时停止控制线程以移动到初始位置")
            self._stop_event.set()
            self._thread.join(timeout=2.0)
            self._stop_event.clear()
        # ==================== 停止结束 ====================

        # 获取当前位置
        robot = self.bus.robot
        start_pos = robot.get_current_pos()

        # 扩展到包含夹爪
        if len(start_pos) < len(INITIAL_POSITION):
            try:
                gripper_pos = robot.get_current_pos_gripper()
                start_pos = np.append(start_pos, gripper_pos)
            except:
                start_pos = np.append(start_pos, 1.6)

        # 平滑插值移动（使用位置速度模式）
        steps = int(duration_s * 50)  # 50Hz，更平滑
        prev_pos = start_pos.copy()  # 初始化 prev_pos

        for i in range(steps):
            alpha = (i + 1) / steps
            alpha_smooth = 3 * alpha**2 - 2 * alpha**3

            target_pos = [(1 - alpha_smooth) * s + alpha_smooth * t
                         for s, t in zip(start_pos, INITIAL_POSITION)]

            dt = 0.02
            target_vel = [(target_pos[j] - prev_pos[j]) / dt for j in range(len(target_pos))]
            prev_pos = target_pos.copy()

            # 计算重力补偿
            try:
                tau_gravity = robot.get_Gravity()
                tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])[:len(tau_gravity)]
                tau_gravity = np.clip(tau_gravity, -tau_limit, tau_limit)
            except:
                tau_gravity = np.zeros(6)

            # 前6个关节：位置速度模式 + 重力补偿
            kp = [20.0, 20.0, 20.0, 10.0, 5.0, 5.0]
            kd = [2.0, 2.0, 2.0, 1.0, 0.5, 0.5]
            for j in range(6):
                tqe = tau_gravity[j] if j < len(tau_gravity) else 0.0
                robot.Motors[j].pos_vel_tqe_kp_kd(target_pos[j], target_vel[j], tqe, kp[j], kd[j])

            # 夹爪：保持1.6位置，小刚度
            if len(target_pos) > 6:
                robot.Motors[6].pos_vel_tqe_kp_kd(target_pos[6], 0.0, 0.0, 4.0, 0.4)

            robot.motor_send_cmd()
            time.sleep(0.02)

        # 更新 bus.target_positions 为初始位置，避免下次 send_action 从旧位置跳动
        self.bus.target_positions = np.array(INITIAL_POSITION[:len(self.bus.target_positions)])

        # ==================== 恢复控制线程 ====================
        if was_running:
            self._thread = threading.Thread(target=self._control_loop, daemon=True)
            self._thread.start()
        # ==================== 恢复结束 ====================

        # ==================== 恢复示教模式 ====================
        if was_teaching_mode:
            self.teaching_mode = True
            logger.info("✓ 已到达初始位置，重新启用示教模式")
        else:
            logger.info("✓ 已到达初始位置")
        # ==================== 恢复结束 ====================

    def get_initial_position(self):
        """
        获取固定的初始位置

        Returns:
            dict: 初始位置的action字典
        """
        INITIAL_POSITION = [0.0, 1.57, 1.57, -1.57, 0.0, 0.0, 1.6]

        action = {}
        for i, name in enumerate(self.joint_names):
            if i < len(INITIAL_POSITION):
                action[f"{name}.pos"] = INITIAL_POSITION[i]

        return action

    def move_to_zero_position(self, duration_s=5.0):
        """
        平滑移动到零位（所有关节归零）

        Args:
            duration_s: 移动持续时间（秒），默认5秒
        """
        ZERO_POSITION = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.6]

        logger.info(f"平滑移动到零位: {ZERO_POSITION} (耗时 {duration_s}秒)")

        # 临时禁用示教模式
        was_teaching_mode = self.teaching_mode
        if was_teaching_mode:
            self.teaching_mode = False
            logger.info("临时禁用示教模式以移动到零位")

        # 临时停止控制线程
        was_running = self._thread is not None and self._thread.is_alive()
        if was_running:
            logger.info("临时停止控制线程以移动到零位")
            self._stop_event.set()
            self._thread.join(timeout=2.0)
            self._stop_event.clear()

        # 获取当前位置
        robot = self.bus.robot
        start_pos = robot.get_current_pos()

        # 扩展到包含夹爪
        if len(start_pos) < len(ZERO_POSITION):
            try:
                gripper_pos = robot.get_current_pos_gripper()
                start_pos = np.append(start_pos, gripper_pos)
            except:
                start_pos = np.append(start_pos, 1.6)

        # 平滑插值移动
        steps = int(duration_s * 50)
        prev_pos = start_pos.copy()

        for i in range(steps):
            alpha = (i + 1) / steps
            alpha_smooth = 3 * alpha**2 - 2 * alpha**3

            target_pos = [(1 - alpha_smooth) * s + alpha_smooth * t
                         for s, t in zip(start_pos, ZERO_POSITION)]

            dt = 0.02
            target_vel = [(target_pos[j] - prev_pos[j]) / dt for j in range(len(target_pos))]
            prev_pos = target_pos.copy()

            # 计算重力补偿
            try:
                tau_gravity = robot.get_Gravity()
                tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])[:len(tau_gravity)]
                tau_gravity = np.clip(tau_gravity, -tau_limit, tau_limit)
            except:
                tau_gravity = np.zeros(6)

            # 前6个关节：位置速度模式 + 重力补偿
            kp = [20.0, 20.0, 20.0, 10.0, 5.0, 5.0]
            kd = [2.0, 2.0, 2.0, 1.0, 0.5, 0.5]
            for j in range(6):
                tqe = tau_gravity[j] if j < len(tau_gravity) else 0.0
                robot.Motors[j].pos_vel_tqe_kp_kd(target_pos[j], target_vel[j], tqe, kp[j], kd[j])

            # 夹爪：保持1.6位置，小刚度
            if len(target_pos) > 6:
                robot.Motors[6].pos_vel_tqe_kp_kd(target_pos[6], 0.0, 0.0, 4.0, 0.4)

            robot.motor_send_cmd()
            time.sleep(0.02)

        # 更新 bus.target_positions
        self.bus.target_positions = np.array(ZERO_POSITION[:len(self.bus.target_positions)])

        # 恢复控制线程
        if was_running:
            self._thread = threading.Thread(target=self._control_loop, daemon=True)
            self._thread.start()

        # 恢复示教模式
        if was_teaching_mode:
            self.teaching_mode = True
            logger.info("✓ 已到达零位，重新启用示教模式")
        else:
            logger.info("✓ 已到达零位")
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
        logger.info("Gravity compensation loop stopped.")
