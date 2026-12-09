## Cerberus ROS2 Robot Client Workspace

This is repository contains Cerberus navigation system with a bridge to the host machine Unity program.

## Installation

You should clone this repo to the robot's home directory i.e. ~/
Then run the installing script.

`sudo ./installer.sh`

## Usage

You can use the python script to start and stop the system

To start the system

`./cb_main_service.py`

`./cb_main_service.py ros-only` will start only ros2
`./cb_main_service.py terminal-only` will start only terminal
