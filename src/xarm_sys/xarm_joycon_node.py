#!/usr/bin/env python3
import os
import sys
import time
import math

import mujoco
import mujoco.viewer
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import Empty


class XarmJoyconNode(Node):
    def __init__(self):
        super().__init__('xarm_joycon_node')
        self.declare_parameter('xarm_ip', os.environ.get('XARM_IP', '192.168.1.199'))
        self.declare_parameter('control_real', False)

        self.xarm_ip = self.get_parameter('xarm_ip').value
        self.control_real = bool(self.get_parameter('control_real').value)

        default_root = '/data/ros_joycon_rlds/src/xarm_sys/scripts/xarm_joycon'
        self.pipeline_root = os.environ.get('XARM_JOYCON_ROOT', default_root)
        if self.pipeline_root not in sys.path:
            sys.path.append(self.pipeline_root)

        from lerobot_kinematics import xarm6_lerobot_FK, xarm6_lerobot_IK
        from joyconrobotics.joyconrobotics import JoyconRobotics
        from xarm.wrapper import XArmAPI

        self.xarm6_lerobot_FK = xarm6_lerobot_FK
        self.xarm6_lerobot_IK = xarm6_lerobot_IK
        self.JoyconRobotics = JoyconRobotics
        self.XArmAPI = XArmAPI

        self.pub_action = self.create_publisher(Float64MultiArray, '/robot_action', 10)
        self.pub_state = self.create_publisher(Float64MultiArray, '/robot_state', 10)
        self.pub_record_toggle = self.create_publisher(Empty, '/record_toggle', 10)

        np.set_printoptions(linewidth=200)
        os.environ['MUJOCO_GL'] = 'egl'

        self.arm = self.XArmAPI(self.xarm_ip)
        self.arm.motion_enable(enable=True)
        self.arm.set_gripper_enable(enable=True)
        self.arm.set_mode(6)
        self.arm.set_state(0)

        self.get_logger().info(f'Connected xArm target IP: {self.xarm_ip}')
        self.get_logger().info(f"Real arm control: {'ON' if self.control_real else 'OFF (sim-only)'}")

        self.joint_names = [
            'robot0:shoulder_pan_joint',
            'robot0:shoulder_lift_joint',
            'robot0:elbow_flex_joint',
            'robot0:forearm_roll_joint',
            'robot0:wrist_flex_joint',
            'robot0:wrist_roll_joint',
        ]
        self.gripper_names = ['robot0:left_finger_joint', 'robot0:right_finger_joint']

        xml_path = os.path.join(self.pipeline_root, 'examples', 'scene_xarm6.xml')
        self.mjmodel = mujoco.MjModel.from_xml_path(xml_path)
        self.mjdata = mujoco.MjData(self.mjmodel)
        self.qpos_indices = np.array([self.mjmodel.jnt_qposadr[self.mjmodel.joint(name).id] for name in self.joint_names])
        self.gripper_indices = np.array([self.mjmodel.jnt_qposadr[self.mjmodel.joint(name).id] for name in self.gripper_names])

        self.roll_speed = 0.03
        self.roll_range = 2.007
        self.control_frequency = 30.0
        self.time_interval = 1.0 / self.control_frequency

        self.joint_limits_rad = {
            0: (np.deg2rad(-360), np.deg2rad(360)),
            1: (np.deg2rad(-117), np.deg2rad(116)),
            2: (np.deg2rad(-219), np.deg2rad(10)),
            3: (np.deg2rad(100), np.deg2rad(283)),
            4: (np.deg2rad(-20), np.deg2rad(180)),
            5: (np.deg2rad(-100), np.deg2rad(80)),
        }

    def unwrap_and_clamp_angles_rad(self, curr_joint_angles, target_joint_angles):
        curr_joint_angles = np.array(curr_joint_angles)
        target_joint_angles = np.array(target_joint_angles)

        delta = target_joint_angles - curr_joint_angles
        delta_unwrapped = (delta + np.pi) % (2 * np.pi) - np.pi
        target_unwrapped = curr_joint_angles + delta_unwrapped

        clamped = []
        for i in range(6):
            lower, upper = self.joint_limits_rad[i]
            val = target_unwrapped[i]
            clamped.append(np.clip(val, lower, upper))
        return clamped

    def run(self):
        init_qpos = np.array([14.1, -8, -24.7, 196.9, 62.3, -8.8])
        
        #init_qpos = np.array([4.3, 15.5, -9.4, 182.6, 100.4, 0.3])
        init_qpos = np.radians(init_qpos)
        self.arm.set_servo_angle(angle=init_qpos, speed=8, is_radian=True)

        self.mjdata.qpos[self.qpos_indices] = init_qpos

        init_gpos = self.xarm6_lerobot_FK(init_qpos, self.arm)
        offset_position_m = init_gpos[0:3]
        offset_euler_rad = np.radians(init_gpos[3:])

        control_glimit = [
            [-0.665, -0.665, -0.380, -3.1, -3.1, -3.1],
            [0.665, 0.665, 0.940, 3.1, 3.1, 3.1],
        ]

        joyconrobotics_right = self.JoyconRobotics(
            device='right',
            horizontal_stick_mode='yaw_diff',
            close_y=False,
            limit_dof=True,
            glimit=control_glimit,
            offset_position_m=offset_position_m,
            offset_euler_rad=offset_euler_rad,
            common_rad=False,
            lerobot=True,
            pitch_down_double=True,
        )

        initial_pitch = joyconrobotics_right.get_control()[0][4]
        open_state = -0.029
        close_state = 0
        gripper_speed = 0.001
        gripper_state = open_state

        t = 0
        roll_diff = 0
        target_gpos_last = init_gpos.copy()
        prev_button_control = 0
        prev_record_pressed = 0

        with mujoco.viewer.launch_passive(self.mjmodel, self.mjdata) as viewer:
            start = time.time()
            while rclpy.ok() and viewer.is_running() and time.time() - start < 1000:
                step_start = time.time()

                if t == 0:
                    self.mjdata.qpos[self.qpos_indices] = init_qpos
                    mujoco.mj_step(self.mjmodel, self.mjdata)
                    viewer.sync()

                t += 1
                target_pose, gripper_state_r, button_control, roll_change = joyconrobotics_right.get_control()
                record_pressed = int(joyconrobotics_right.joycon.get_button_x())
                if record_pressed == 1 and prev_record_pressed == 0:
                    self.pub_record_toggle.publish(Empty())
                    self.get_logger().info('JoyCon button X pressed: published /record_toggle')
                prev_record_pressed = record_pressed
                prev_button_control = button_control
                x_r, y_r, z_r, roll_r, pitch_r, yaw_r = target_pose

                # Ensure X is dedicated to recording only: ignore any forward delta induced by X.
                if record_pressed == 1:
                    x_r = float(target_gpos_last[0])

                delta_pitch = pitch_r - initial_pitch
                corrected_pitch = initial_pitch - delta_pitch
                right_target_gpos = np.array([x_r, y_r, z_r, roll_r, corrected_pitch, yaw_r])

                qpos_inv, ik_success = self.xarm6_lerobot_IK(self.mjdata.qpos[self.qpos_indices], right_target_gpos, self.arm)

                if ik_success:
                    _, curr_angles_rad = self.arm.get_servo_angle(is_radian=True)
                    command_angles_rad = self.unwrap_and_clamp_angles_rad(curr_angles_rad[:-1], qpos_inv)

                    _, curr_gripper_state = self.arm.get_gripper_position()
                    curr_state_msg = np.append(np.rad2deg(curr_angles_rad[:-1]), curr_gripper_state)

                    if roll_change == -1 and roll_diff > (0 - self.roll_range):
                        roll_diff -= self.roll_speed
                    if roll_change == 1 and roll_diff < self.roll_range:
                        roll_diff += self.roll_speed

                    command_angles_rad[5] += roll_diff

                    if gripper_state_r == 1:
                        curr_action_msg = np.append(np.rad2deg(command_angles_rad), 730)
                    else:
                        curr_action_msg = np.append(np.rad2deg(command_angles_rad), 50)

                    state_msg = Float64MultiArray(data=curr_state_msg.tolist())
                    action_msg = Float64MultiArray(data=curr_action_msg.tolist())
                    self.pub_state.publish(state_msg)
                    self.pub_action.publish(action_msg)

                    if gripper_state_r == 1 and gripper_state < close_state:
                        gripper_state += gripper_speed
                    elif gripper_state_r == 0 and gripper_state > open_state:
                        gripper_state -= gripper_speed

                    mj_joints = np.append(command_angles_rad, [gripper_state, gripper_state])
                    all_indices = np.concatenate([self.qpos_indices, self.gripper_indices])
                    self.mjdata.qpos[all_indices] = mj_joints
                    mujoco.mj_step(self.mjmodel, self.mjdata)

                    if self.control_real:
                        self.arm.set_servo_angle(angle=command_angles_rad, speed=80, is_radian=True)
                        if gripper_state_r == 1:
                            self.arm.set_gripper_position(pos=730, wait=False)
                        else:
                            self.arm.set_gripper_position(pos=50, wait=False)

                    viewer.sync()
                    target_gpos_last = right_target_gpos.copy()
                else:
                    joyconrobotics_right.set_position = target_gpos_last[0:3]
                    joyconrobotics_right.set_euler = init_gpos[3:]

                time_until_next_step = self.time_interval - (time.time() - step_start)
                if time_until_next_step > 0:
                    time.sleep(time_until_next_step)
                time.sleep(0.001)


def main():
    rclpy.init()
    node = XarmJoyconNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
