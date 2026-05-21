# XRoboToolkit Twist2 Neck Controller

Make sure you have [XRoboToolkit PC Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) installed and running. Also ensure you have cloned the [XRoboToolkit-Teleop-Sample-Python](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python) library and have set up your conda/python virtual environment.
Finally, you should be part of the dialout group in order for serial communication to work.

## Usage
1.  Set your Dynamixels' configuration (ie ID, baud rate, center value) in `/config/config.json`.
2.  Activate your python enviroment
3.  Run the startup script,
    ```bash
    python3 run_twist2_neck.py
    ```


Alternatively, you can use the standalone controller in a seperate project by including `/hardware/twist2_neck_controller.py`.