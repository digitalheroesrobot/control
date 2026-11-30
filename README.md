# Python Version 
which python
python --version

/usr/bin/python3 --version

# Create Env
cd ~/openarmx_ws/src/openarmx_control_station

deactivate 2>/dev/null || true
conda deactivate 2>/dev/null || true

sudo apt install -y python3-venv python3-pip

/usr/bin/python3 -m venv --system-site-packages .venv_ros

source .venv_ros/bin/activate

python -m pip install --upgrade pip
python -m pip install PySide6

# GUI
source /opt/ros/humble/setup.bash
source ~/openarmx_ws/install/setup.bash
source ~/openarmx_ws/src/openarmx_tools/install/setup.bash

cd ~/openarmx_ws/src/openarmx_control_station

source .venv_ros/bin/activate

python main.py

