"""TWIST2 neck XRoboToolkit controller."""

import threading
import time
from typing import cast

from numpy.typing import NDArray

import meshcat.transformations as tf
import numpy as np

from dynamixel_easy_sdk import Connector, Motor, OperatingMode

from common.xr_client import XrClient
from numpy.ma.core import clip


class Twist2NeckController:
    """Controller for TWIST2 Neck."""

    def __init__(
        self,
        xr_client: XrClient,
        device_name: str,
        baudrate: int,
        yaw_id: int,
        yaw_center: int,
        yaw_range: tuple[int, int],
        yaw_ratio: float,
        pitch_id: int,
        pitch_center: int,
        pitch_range: tuple[int, int],
        pitch_ratio: float,
        resolution: int
    ) -> None:
        """
        Initialize controller.

        :param XrClient xr_client: XR Client
        :param str device_name: Name of port/device to connect to
        :param int baudrate: Baudate of port/device
        :param int yaw_id: ID of yaw motor
        :param int yaw_center: Center position of yaw motor
        :param tuple[int, int] yaw_range: Range of yaw motor
        :param float yaw_ratio: Gear ratio of yaw motor to yaw link
        :param int pitch_id: ID of pitch motor
        :param int pitch_center: Center position of pitch motor
        :param tuple[int, int] pitch_range: Range of pitch motor position
        :param float pitch_ratio: Gear ratio of pitch motor to pitch link
        :param int resolution: Resolution of motor
        """
        self.xr_client = xr_client
        self.tf = tf
        
        self.yaw_id: int = yaw_id
        self.pitch_id: int = pitch_id
        self.yaw_center: int = yaw_center
        self.yaw_range: tuple[int, int] = yaw_range
        self.pitch_center: int = pitch_center
        self.pitch_range: tuple[int, int] = pitch_range
        self.yaw_ratio: float = yaw_ratio
        self.pitch_ratio: float = pitch_ratio
        self.rad2int: float = resolution / (2 * np.pi)

        self.connector: Connector = Connector(device_name, baudrate)
        self.yaw_motor: Motor = self.connector.createMotor(yaw_id)
        self.pitch_motor: Motor = self.connector.createMotor(pitch_id)
        
        self.init_motors()
        
    def init_motors(self):
        """Initialize motors."""
        print('Initializing motors')
        # init yaw motor
        self.yaw_motor.disableTorque()
        self.yaw_motor.setOperatingMode(OperatingMode.POSITION)
        self.yaw_motor.enableTorque()
        self.yaw_motor.LEDOn()

        # init pitch motor
        self.pitch_motor.disableTorque()
        self.pitch_motor.setOperatingMode(OperatingMode.POSITION)
        self.pitch_motor.enableTorque()
        self.pitch_motor.LEDOn()

    def yawrad2int(self, yaw: float) -> int:
        """Map yaw angle to Dynamixel position."""
        pos = cast(int, 
            np.clip(
                self.yaw_center + round(yaw * self.yaw_ratio * self.rad2int),
                *self.yaw_range,
            ))

        return pos

    def pitchrad2int(self, pitch: float) -> int:
        """Map pitch angle to Dynamixel position."""
        pos = cast(int, 
            np.clip(
                self.pitch_center + round(pitch * self.pitch_ratio * self.rad2int),
                *self.pitch_range,
            ))

        return pos

    def set_pos(self, yaw: float, pitch: float):
        """Send neck position to Dynamixels."""
        yaw_int = self.yawrad2int(yaw)
        pitch_int = self.pitchrad2int(pitch)

        self.yaw_motor.setGoalPosition(yaw_int)
        self.pitch_motor.setGoalPosition(pitch_int)

    def get_target_orientation(self) -> tuple[float, float]:
        """Get current head orientation (pitch, yaw) from Robotics Service."""
        try:
            head_pose = cast(list[float], self.xr_client.get_pose_by_name("headset"))
            quat = np.array([head_pose[6], head_pose[3], head_pose[4], head_pose[5]])  # [w, x, y, z]
            rot_matrix = cast(NDArray[np.float64], self.tf.quaternion_matrix(quat)[:3, :3])
            euler = cast(tuple[float, float, float, float], self.tf.euler_from_matrix(rot_matrix, "rzxy"))
            currentYaw = euler[2]
            currentPitch = euler[1]
            
            return currentYaw, currentPitch
            
        except Exception as e:
            print(f'Error fetching head orientation: {e}')
            return 0.0, 0.0  # Default values in case of error

    def run(self, stop_event: threading.Event=threading.Event()):
        control_thread = threading.Thread(
            target=self.run_thread,
            args=(stop_event,),
        )
        control_thread.start()

        while not stop_event.is_set():
            try:
                time.sleep(0.01)
            except KeyboardInterrupt:
                print('Stopping neck control...')
                stop_event.set()

        control_thread.join()

    def run_thread(self, stop_event: threading.Event):
        """Main loop for head tracking and updating neck position."""
        print('TWIST2 neck control starting..')
        last_yaw = 0.0
        last_pitch = 0.0

        try:
            while not stop_event.is_set():
                current_yaw, current_pitch = self.get_target_orientation()
                # ensure value is within [-pi, pi]
                current_yaw = (current_yaw + np.pi) % (2 * np.pi) - np.pi
                current_pitch = (current_pitch + np.pi) % (2 * np.pi) - np.pi

                print(f'Current orientation: f{current_yaw:.2f}   f{current_pitch:.2f}')

                self.set_pos(current_yaw, current_pitch)

        except Exception as e:
            print(f'Exception in head control loop: {e}')
        finally:
            self.deinit_motors()

    def deinit_motors(self):
        """Safely deactivate motors."""
        print('Turning off motors')

        self.yaw_motor.disableTorque()
        self.yaw_motor.LEDOff()
        
        self.pitch_motor.disableTorque()
        self.pitch_motor.LEDOff()

        print('Motors are now off')

    def close(self):
        """Close controller and clean up resources."""
        self.deinit_motors()
        self.connector.closePort()

    def __del__(self):
        """Ensure resources are released when controller is deleted."""
        self.close()
    