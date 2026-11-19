
# Requirements
1. Ubuntun OS (24.04)
2. ROS2 Jazzy
3. Gazebo Harmonic, PX4 SITL

# Install MAVROS
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh

# Python environment for YOLO
python3 -m venv ~/track_env --system-site-packages
source ~/track_env/bin/activate
pip install ultralytics lap
pip install "setuptools<80"      # keeps colcon working
deactivate

# Create ROS2 Package and add the files
mkdir -p ~/<your_ws>/src
