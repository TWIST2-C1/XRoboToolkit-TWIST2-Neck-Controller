import threading
import time
import json

import tyro
from common.xr_client import XrClient
from hardware.twist2_neck_controller import Twist2NeckController


def main(config_fpath: str='./config/config.json'):
    """
    Run TWIST2 Neck controller.

    Args:
        config_fpath: Filepath to configuration file
    """

    with open(config_fpath, 'r') as config_file:
        config = json.load(config_file)

    xr_client = XrClient()
    neck_controller = Twist2NeckController(
        xr_client=xr_client,
        device_name=config['device_name'],
        baudrate=config['baudrate'],
        yaw_id=config['yaw_id'],
        yaw_center=config['yaw_center'],
        yaw_range=(config['yaw_min'], config['yaw_max']),
        yaw_ratio=config['yaw_ratio'],
        pitch_id=config['pitch_id'],
        pitch_center=config['pitch_center'],
        pitch_range=(config['pitch_min'], config['pitch_max']),
        pitch_ratio=config['pitch_ratio'],
        resolution=config['resolution']
    )

    print(f'Starting controller with config file loaded from f{config_fpath}')

    stop_signal = threading.Event()
    controller_thread = threading.Thread(
        target=neck_controller.run_thread,
        args=(stop_signal,),
    )

    controller_thread.start()

    while not stop_signal.is_set():
        try:
            time.sleep(0.01)
        except KeyboardInterrupt:
            print('Keyboard interrupt; exiting..')
            stop_signal.set()

    controller_thread.join()

    neck_controller.close()
    print('Controller stopped.')

if __name__ == "__main__":
    tyro.cli(main)
