#!/usr/bin/env python3
import os
import re
import time
import signal
import threading
import subprocess
import shutil

import cv2
import numpy as np
from num2words import num2words

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import Empty
from cv_bridge import CvBridge


def center_crop_and_resize(image, crop_h, crop_w, out_h=448, out_w=448):
    h, w = image.shape[:2]
    start_y = max((h - crop_h) // 2, 0)
    start_x = max((w - crop_w) // 2, 0)
    cropped = image[start_y:start_y + crop_h, start_x:start_x + crop_w]
    return cv2.resize(cropped, (out_w, out_h))


def speak(text):
    try:
        def replace_numbers(match):
            return num2words(int(match.group()))
        text = re.sub(r'\b\d+\b', replace_numbers, text)
        subprocess.run(['espeak-ng', '-v', 'en', '-s', '150', text], check=False)
    except Exception:
        pass


class EpisodeRecorderNode(Node):
    def __init__(self):
        super().__init__('episode_recorder_node')
        self.bridge = CvBridge()
        self.lock = threading.Lock()

        self.latest_image_1 = None
        self.latest_image_2 = None
        self.preview_image_1 = None
        self.preview_image_2 = None
        self.latest_state = None
        self.latest_action = None

        self.recording = False
        self.episode = []
        self.exit_flag = False
        self.pending_toggle = False

        self.declare_parameter('num_episodes', 100)
        self.declare_parameter('record_duration', 90)
        self.declare_parameter('rest_duration', 30)
        self.declare_parameter('continue_recording', True)
        self.declare_parameter('save_dir', os.path.expanduser('~/ros_save_data/separate_coke_and_aprite_0715'))
        self.declare_parameter('manual_toggle_mode', True)
        self.declare_parameter('screen_recording_enabled', True)
        self.declare_parameter('screen_recording_fps', 30)
        self.declare_parameter('save_format', 'npz')

        self.num_episodes = int(self.get_parameter('num_episodes').value)
        self.record_duration = int(self.get_parameter('record_duration').value)
        self.rest_duration = int(self.get_parameter('rest_duration').value)
        self.continue_recording = bool(self.get_parameter('continue_recording').value)
        self.save_dir = str(self.get_parameter('save_dir').value)
        self.manual_toggle_mode = bool(self.get_parameter('manual_toggle_mode').value)
        self.screen_recording_enabled = bool(self.get_parameter('screen_recording_enabled').value)
        self.screen_recording_fps = int(self.get_parameter('screen_recording_fps').value)
        self.save_format = str(self.get_parameter('save_format').value).lower()
        self.video_dir = os.path.join(self.save_dir, 'videos')
        self.screen_record_proc = None
        self.current_episode_id = None

        os.makedirs(self.save_dir, exist_ok=True)
        os.makedirs(self.video_dir, exist_ok=True)

        self.create_subscription(Image, '/cam_1', self.image1_callback, 10)
        self.create_subscription(Image, '/cam_2', self.image2_callback, 10)
        self.create_subscription(Float64MultiArray, '/robot_state', self.state_callback, 50)
        self.create_subscription(Float64MultiArray, '/robot_action', self.action_callback, 50)
        self.create_subscription(Empty, '/record_toggle', self.record_toggle_callback, 10)

    def record_toggle_callback(self, _msg):
        with self.lock:
            self.pending_toggle = True

    def start_screen_recording(self, episode_id):
        if not self.screen_recording_enabled:
            return
        if self.screen_record_proc is not None:
            self.get_logger().warn('Screen recorder already running, skip duplicate start.')
            return
        if shutil.which('ffmpeg') is None:
            self.get_logger().warn('ffmpeg not found, skip screen recording.')
            return

        display = os.environ.get('DISPLAY', ':0')
        output_path = os.path.join(self.video_dir, f'lerobot_episode_{episode_id}.mp4')
        cmd = [
            'ffmpeg',
            '-y',
            '-f',
            'x11grab',
            '-draw_mouse',
            '1',
            '-framerate',
            str(self.screen_recording_fps),
            '-i',
            display,
            '-vcodec',
            'libx264',
            '-preset',
            'ultrafast',
            '-pix_fmt',
            'yuv420p',
            output_path,
        ]
        try:
            self.screen_record_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self.get_logger().info(f'Screen recording started: {output_path}')
        except Exception as e:
            self.screen_record_proc = None
            self.get_logger().warn(f'Failed to start screen recording: {e}')

    def stop_screen_recording(self):
        if self.screen_record_proc is None:
            return
        try:
            self.screen_record_proc.terminate()
            self.screen_record_proc.wait(timeout=3.0)
        except Exception:
            try:
                self.screen_record_proc.kill()
            except Exception:
                pass
        finally:
            self.screen_record_proc = None
            self.get_logger().info('Screen recording stopped.')

    def image1_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            cropped_resized = center_crop_and_resize(cv_image, crop_h=720, crop_w=720)
        except Exception as e:
            self.get_logger().error(f'Failed to convert cam_1 image: {e}')
            return
        with self.lock:
            self.latest_image_1 = cropped_resized
            self.preview_image_1 = cropped_resized.copy()
            self.try_record()

    def image2_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            cropped_resized = center_crop_and_resize(cv_image, crop_h=720, crop_w=720)
        except Exception as e:
            self.get_logger().error(f'Failed to convert cam_2 image: {e}')
            return
        with self.lock:
            self.latest_image_2 = cropped_resized
            self.preview_image_2 = cropped_resized.copy()
            self.try_record()

    def state_callback(self, msg):
        with self.lock:
            self.latest_state = np.array(msg.data, dtype=np.float64)
            self.try_record()

    def action_callback(self, msg):
        with self.lock:
            self.latest_action = np.array(msg.data, dtype=np.float64)
            self.try_record()

    def try_record(self):
        if not self.recording:
            return

        if (
            self.latest_image_1 is not None
            and self.latest_image_2 is not None
            and self.latest_state is not None
            and self.latest_action is not None
        ):
            ts = {
                'image_1': self.latest_image_1.copy(),
                'image_2': self.latest_image_2.copy(),
                'state': self.latest_state.copy(),
                'action': self.latest_action.copy(),
            }
            self.episode.append(ts)
            self.latest_state = None
            self.latest_action = None

    def get_last_frames(self):
        with self.lock:
            img1 = self.preview_image_1.copy() if self.preview_image_1 is not None else None
            img2 = self.preview_image_2.copy() if self.preview_image_2 is not None else None
            return img1, img2

    def save_episode(self, episode_id):
        if not self.episode:
            self.get_logger().warn('No data recorded, skipping save.')
            return

        if self.save_format == 'rlds':
            try:
                import tensorflow as tf
                import rlds

                def rlds_signature(example):
                    def nested_spec(d):
                        if isinstance(d, dict):
                            return {k: nested_spec(v) for k, v in d.items()}
                        return d
                    return nested_spec(example)

                tfrecord_path = os.path.join(self.save_dir, f'lerobot_episode_{episode_id}')
                rlds_episode = []
                for i, ts in enumerate(self.episode):
                    img1_encoded = cv2.imencode('.jpg', ts['image_1'])[1].tobytes()
                    img2_encoded = cv2.imencode('.jpg', ts['image_2'])[1].tobytes()

                    rlds_episode.append({
                        'observation': {
                            'image_1': img1_encoded,
                            'image_2': img2_encoded,
                            'state': ts['state'],
                        },
                        'action': ts['action'],
                        'is_first': i == 0,
                        'is_last': i == len(self.episode) - 1,
                        'is_terminal': i == len(self.episode) - 1,
                    })

                ds = tf.data.Dataset.from_generator(
                    lambda: (step for step in rlds_episode),
                    output_signature=rlds_signature({
                        'observation': {
                            'image_1': tf.TensorSpec(shape=(), dtype=tf.string),
                            'image_2': tf.TensorSpec(shape=(), dtype=tf.string),
                            'state': tf.TensorSpec(shape=(len(self.episode[0]['state']),), dtype=tf.float64),
                        },
                        'action': tf.TensorSpec(shape=(len(self.episode[0]['action']),), dtype=tf.float64),
                        'is_first': tf.TensorSpec(shape=(), dtype=tf.bool),
                        'is_last': tf.TensorSpec(shape=(), dtype=tf.bool),
                        'is_terminal': tf.TensorSpec(shape=(), dtype=tf.bool),
                    }),
                )
                tf.data.experimental.save(ds, tfrecord_path)
                self.get_logger().info(f'RLDS episode saved to {tfrecord_path}')
            except Exception as e:
                self.get_logger().error(f'Failed to save RLDS episode: {e}')
        else:
            npz_path = os.path.join(self.save_dir, f'lerobot_episode_{episode_id}.npz')
            try:
                image_1 = np.stack([ts['image_1'] for ts in self.episode], axis=0)
                image_2 = np.stack([ts['image_2'] for ts in self.episode], axis=0)
                state = np.stack([ts['state'] for ts in self.episode], axis=0)
                action = np.stack([ts['action'] for ts in self.episode], axis=0)
                np.savez_compressed(
                    npz_path,
                    image_1=image_1,
                    image_2=image_2,
                    state=state,
                    action=action,
                )
                self.get_logger().info(f'NPZ episode saved to {npz_path}')
            except Exception as e:
                self.get_logger().error(f'Failed to save NPZ episode: {e}')

        self.episode = []

    def get_next_episode_id(self):
        pattern = re.compile(r'^lerobot_episode_(\d+)(?:$|\.)')
        episode_ids = []

        for base_dir in (self.save_dir, self.video_dir):
            if not os.path.isdir(base_dir):
                continue
            for name in os.listdir(base_dir):
                match = pattern.match(name)
                if match:
                    episode_ids.append(int(match.group(1)))

        return max(episode_ids, default=0) + 1

    def run_schedule(self):
        cv2.namedWindow('Preview: cam_1', cv2.WINDOW_NORMAL)
        cv2.namedWindow('Preview: cam_2', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Preview: cam_1', 640, 360)
        cv2.resizeWindow('Preview: cam_2', 640, 360)

        start_id = self.get_next_episode_id() if self.continue_recording else 1

        for episode_id in range(start_id, start_id + self.num_episodes):
            if self.exit_flag or not rclpy.ok():
                break

            msg = f'recording episode {episode_id}'
            self.get_logger().info(f'{msg}, duration {self.record_duration}s')
            speak(msg)

            self.recording = True
            start_time = time.time()
            while (time.time() - start_time < self.record_duration) and rclpy.ok() and not self.exit_flag:
                frame1, frame2 = self.get_last_frames()

                if frame1 is not None:
                    cv2.putText(
                        frame1,
                        f'Recording: {int(time.time() - start_time)} s',
                        (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (0, 255, 0),
                        2,
                    )
                    cv2.imshow('Preview: cam_1', frame1)
                if frame2 is not None:
                    cv2.putText(
                        frame2,
                        f'Recording: {int(time.time() - start_time)} s',
                        (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (0, 255, 0),
                        2,
                    )
                    cv2.imshow('Preview: cam_2', frame2)

                key = cv2.waitKey(10)
                if key == ord('q'):
                    self.get_logger().info('Recording interrupted by user.')
                    self.exit_flag = True
                    break

            self.recording = False
            if self.exit_flag or not rclpy.ok():
                break

            speak(f'recording completed, saving episode {episode_id}')
            self.save_episode(episode_id)

            if self.rest_duration > 0:
                rest_msg = f'resting {self.rest_duration} seconds before next episode'
                self.get_logger().info(rest_msg)
                rest_start = time.time()
                while (time.time() - rest_start < self.rest_duration) and rclpy.ok() and not self.exit_flag:
                    cv2.waitKey(10)
                    time.sleep(0.05)

        cv2.destroyAllWindows()
        self.get_logger().info('Recorder schedule finished.')
        rclpy.shutdown()

    def _start_manual_recording(self, episode_id):
        self.episode = []
        self.latest_state = None
        self.latest_action = None
        self.recording = True
        self.current_episode_id = episode_id
        self.manual_record_start_time = time.time()
        self.start_screen_recording(episode_id)
        self.get_logger().info('Manual recording started.')
        speak('manual recording started')

    def _stop_manual_recording_and_save(self, episode_id):
        self.recording = False
        self.stop_screen_recording()
        duration_s = int(time.time() - self.manual_record_start_time)
        self.get_logger().info(f'Manual recording stopped. Duration: {duration_s}s, saving episode {episode_id}')
        speak(f'recording completed, saving episode {episode_id}')
        self.save_episode(episode_id)
        self.current_episode_id = None

    def run_manual_toggle(self):
        cv2.namedWindow('Preview: cam_1', cv2.WINDOW_NORMAL)
        cv2.namedWindow('Preview: cam_2', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Preview: cam_1', 640, 360)
        cv2.resizeWindow('Preview: cam_2', 640, 360)

        next_episode_id = self.get_next_episode_id() if self.continue_recording else 1
        self.get_logger().info('Manual toggle mode enabled. Press JoyCon A to start/stop recording.')

        while rclpy.ok() and not self.exit_flag:
            frame1, frame2 = self.get_last_frames()
            now = time.time()

            with self.lock:
                should_toggle = self.pending_toggle
                self.pending_toggle = False
                is_recording = self.recording
                start_time = getattr(self, 'manual_record_start_time', now)

            if should_toggle:
                if not is_recording:
                    with self.lock:
                        self._start_manual_recording(next_episode_id)
                else:
                    with self.lock:
                        self._stop_manual_recording_and_save(next_episode_id)
                    next_episode_id += 1

            status_text = 'REC' if is_recording else 'IDLE'
            elapsed_text = int(now - start_time) if is_recording else 0

            if frame1 is not None:
                color = (0, 0, 255) if is_recording else (0, 255, 255)
                cv2.putText(frame1, f'{status_text} {elapsed_text}s', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
                cv2.imshow('Preview: cam_1', frame1)
            if frame2 is not None:
                color = (0, 0, 255) if is_recording else (0, 255, 255)
                cv2.putText(frame2, f'{status_text} {elapsed_text}s', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
                cv2.imshow('Preview: cam_2', frame2)

            key = cv2.waitKey(10)
            if key == ord('q'):
                self.get_logger().info('Manual mode interrupted by user.')
                self.exit_flag = True
                break

            time.sleep(0.02)

        with self.lock:
            if self.recording:
                self._stop_manual_recording_and_save(next_episode_id)
            else:
                self.stop_screen_recording()

        cv2.destroyAllWindows()
        self.get_logger().info('Manual recorder finished.')
        rclpy.shutdown()


def main():
    rclpy.init()
    node = EpisodeRecorderNode()

    def _sigint_handler(signum, frame):
        node.exit_flag = True
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, _sigint_handler)

    worker_target = node.run_manual_toggle if node.manual_toggle_mode else node.run_schedule
    worker = threading.Thread(target=worker_target, daemon=True)
    worker.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.exit_flag = True
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
