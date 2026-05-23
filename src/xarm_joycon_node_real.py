#!/usr/bin/env python3
import os
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class XarmJoyconRealNode(Node):
    def __init__(self):
        super().__init__("xarm_joycon_real_node")

        # -----------------------------
        # 1. ROS 参数
        # -----------------------------
        self.declare_parameter("xarm_ip", os.environ.get("XARM_IP", "192.168.1.199"))
        self.declare_parameter(
            "pipeline_root",
            os.environ.get(
                "XARM_JOYCON_ROOT",
                "/data/ros_joycon_rlds/src/xarm_sys/scripts/xarm_joycon",
            ),
        )

        self.xarm_ip = self.get_parameter("xarm_ip").value
        self.pipeline_root = self.get_parameter("pipeline_root").value

        if self.pipeline_root not in sys.path:
            sys.path.append(self.pipeline_root)

        # -----------------------------
        # 2. 导入外部模块
        # -----------------------------
        from lerobot_kinematics import xarm6_lerobot_FK, xarm6_lerobot_IK
        from joyconrobotics.joyconrobotics import JoyconRobotics
        from xarm.wrapper import XArmAPI

        self.xarm6_lerobot_FK = xarm6_lerobot_FK
        self.xarm6_lerobot_IK = xarm6_lerobot_IK
        self.JoyconRobotics = JoyconRobotics
        self.XArmAPI = XArmAPI

        # -----------------------------
        # 3. ROS topic 发布器
        # -----------------------------
        self.pub_action = self.create_publisher(
            Float64MultiArray, "/robot_action", 10
        )
        self.pub_state = self.create_publisher(
            Float64MultiArray, "/robot_state", 10
        )

        # -----------------------------
        # 4. 连接真实 xArm6
        # -----------------------------
        self.arm = self.XArmAPI(self.xarm_ip)
        self.arm.motion_enable(enable=True)
        self.arm.set_gripper_enable(enable=True)

        # mode=6：servo / 在线控制模式
        self.arm.set_mode(6)
        self.arm.set_state(0)

        self.get_logger().info(f"Connected to real xArm6: {self.xarm_ip}")

        # -----------------------------
        # 5. 控制参数
        # -----------------------------
        self.control_frequency = 30.0
        self.time_interval = 1.0 / self.control_frequency

        self.roll_speed = 0.03
        self.roll_range = 2.007

        self.joint_limits_rad = {
            0: (np.deg2rad(-360), np.deg2rad(360)),
            1: (np.deg2rad(-117), np.deg2rad(116)),
            2: (np.deg2rad(-219), np.deg2rad(10)),
            3: (np.deg2rad(100), np.deg2rad(283)),
            4: (np.deg2rad(-20), np.deg2rad(180)),
            5: (np.deg2rad(-100), np.deg2rad(80)),
        }

    def unwrap_and_clamp_angles_rad(self, curr_joint_angles, target_joint_angles):
        """
        把 IK 输出角度变成离当前角度最近的角度，并限制在关节范围内。
        """
        curr_joint_angles = np.array(curr_joint_angles, dtype=np.float64)
        target_joint_angles = np.array(target_joint_angles, dtype=np.float64)

        delta = target_joint_angles - curr_joint_angles
        delta_unwrapped = (delta + np.pi) % (2 * np.pi) - np.pi
        target_unwrapped = curr_joint_angles + delta_unwrapped

        clamped = []
        for i in range(6):
            lower, upper = self.joint_limits_rad[i]
            clamped.append(np.clip(target_unwrapped[i], lower, upper))

        return np.array(clamped, dtype=np.float64)

    def publish_state_and_action(self, curr_angles_rad, curr_gripper_pos, command_angles_rad, target_gripper_pos):
        """
        发布当前状态和目标动作，方便 episode_recorder_node 录制。
        """
        state = np.append(np.rad2deg(curr_angles_rad), curr_gripper_pos)
        action = np.append(np.rad2deg(command_angles_rad), target_gripper_pos)

        self.pub_state.publish(Float64MultiArray(data=state.tolist()))
        self.pub_action.publish(Float64MultiArray(data=action.tolist()))

    def run(self):
        # -----------------------------
        # 1. 初始机械臂姿态
        # -----------------------------
        init_qpos_deg = np.array([14.1, -8.0, -24.7, 196.9, 62.3, -8.8])
        init_qpos_rad = np.deg2rad(init_qpos_deg)
        #初始六关节角度

        self.get_logger().info("Moving xArm6 to initial pose...")
        self.arm.set_servo_angle(
            angle=init_qpos_rad,
            speed=8,
            is_radian=True,
            wait=True,
        )

        time.sleep(1.0)

        # -----------------------------
        # 2. 用 FK 获取初始末端位姿
        # -----------------------------
        init_gpos = self.xarm6_lerobot_FK(init_qpos_rad, self.arm)
        #夹爪6D位姿：xyz rpy
        offset_position_m = init_gpos[0:3]
        offset_euler_rad = np.radians(init_gpos[3:])

        control_glimit = [
            [-0.665, -0.665, -0.380, -3.1, -3.1, -3.1],
            [0.665, 0.665, 0.940, 3.1, 3.1, 3.1],
        ]

        # -----------------------------
        # 3. 初始化右 Joy-Con
        # -----------------------------
        joycon = self.JoyconRobotics(
            device="right",
            horizontal_stick_mode="yaw_diff",
            close_y=False,
            limit_dof=True,
            glimit=control_glimit,
            offset_position_m=offset_position_m,
            offset_euler_rad=offset_euler_rad,
            common_rad=False,
            lerobot=True,
            pitch_down_double=True,
        )

        initial_pitch = joycon.get_control()[0][4]

        roll_diff = 0.0
        target_gpos_last = init_gpos.copy()

        self.get_logger().info("Start Joy-Con real xArm6 control loop.")

        # -----------------------------
        # 4. 主控制循环
        # -----------------------------
        while rclpy.ok():
            step_start = time.time()

            # 读取 Joy-Con 目标
            target_pose, gripper_state, _, roll_change = joycon.get_control()
            x, y, z, roll, pitch, yaw = target_pose

            # 修正 pitch 方向
            delta_pitch = pitch - initial_pitch
            corrected_pitch = initial_pitch - delta_pitch

            target_gpos = np.array(
                [x, y, z, roll, corrected_pitch, yaw],
                dtype=np.float64,
            )

            # 当前真实关节角
            code, curr_angles_rad = self.arm.get_servo_angle(is_radian=True)
            if code != 0:
                self.get_logger().warn(f"Failed to get servo angle, code={code}")
                continue

            curr_angles_rad = np.array(curr_angles_rad[:6], dtype=np.float64)

            # IK：末端位姿 -> 关节角
            qpos_inv, ik_success = self.xarm6_lerobot_IK(
                curr_angles_rad,
                target_gpos,
                self.arm,
            )

            if not ik_success:
                self.get_logger().warn("IK failed, reverting Joy-Con target pose.")
                joycon.set_position = target_gpos_last[0:3]
                joycon.set_euler = target_gpos_last[3:]
                continue

            command_angles_rad = self.unwrap_and_clamp_angles_rad(
                curr_angles_rad,
                qpos_inv,
            )

            # wrist roll 额外控制
            if roll_change == -1 and roll_diff > -self.roll_range:
                roll_diff -= self.roll_speed
            elif roll_change == 1 and roll_diff < self.roll_range:
                roll_diff += self.roll_speed

            command_angles_rad[5] += roll_diff

            # 夹爪控制
            if gripper_state == 1:
                target_gripper_pos = 730
            else:
                target_gripper_pos = 50

            # 读取当前夹爪位置
            _, curr_gripper_pos = self.arm.get_gripper_position()

            # 发布 state/action
            self.publish_state_and_action(
                curr_angles_rad=curr_angles_rad,
                curr_gripper_pos=curr_gripper_pos,
                command_angles_rad=command_angles_rad,
                target_gripper_pos=target_gripper_pos,
            )

            # 真正控制机械臂
            self.arm.set_servo_angle(
                angle=command_angles_rad,
                speed=80,
                is_radian=True,
                wait=False,
            )

            self.arm.set_gripper_position(
                pos=target_gripper_pos,
                wait=False,
            )

            target_gpos_last = target_gpos.copy()

            # 控制频率保持 30Hz
            elapsed = time.time() - step_start
            sleep_time = self.time_interval - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)


def main():
    rclpy.init()
    node = XarmJoyconRealNode()

    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Stopping xArm6 Joy-Con real node.")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()