
# Requirements
1. Ubuntun OS (24.04)
2. ROS2 Jazzy
3. Gazebo Harmonic, PX4 SITL

# I. Install MAVROS
1. git clone https://github.com/PX4/PX4-Autopilot.git --recursive
2. bash ./PX4-Autopilot/Tools/setup/ubuntu.sh

# II. Python environment for YOLO
1. python3 -m venv ~/track_env --system-site-packages
2. source ~/track_env/bin/activate
3. pip install ultralytics lap
4. pip install "setuptools<80"      # keeps colcon working
5. deactivate

# III. Create ROS2 Package and add the files
 # A. Create ROS2 Package
1. mkdir -p ~/ros2_ws/src
2. cd ros2_ws/src
3. ros2 pkg create --build-type ament_python drone_control \
    --dependencies rclpy mavros_msgs sensor_msgs geometry_msgs launch launch_ros
4. mkdir -p drone_control/launch

 # B. add file to the created package
1. cp follower.py offboard_square.py   ~/ros2_ws/src/drone_control/drone_control/
2. cp follower.launch.py square.launch.py ~/ros2_ws/src/drone_control/launch/

 # C. edit the 'setup.py' file
1. Add "import os" & "from glob import glob" to the top of the file
2. In the "data files" add one line: "(os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),"
3. In the "entry_points" add two lines :" 'follower = drone_control.follower:main', 'offboard_square = drone_control.offboard_square:main', "
 
 # package.xml already contains the depencies from the "ros2 pkg create" command

# IV. Build
1. source /opt/ros/jazzt/setup.bash
2. cd ~/ros2_ws
3. colcon build --packages-select drone _control --symlink-install
4. source install/setup.bash
5. ros2 pkg executables drone_control #should list: follower, offboard_square
 
 #with "--symlink-install", later edits to the Python files take affect without rebuilding. You only need to rebuild after adding files or changing "setup.py"

# V. Run the Simulation (1st Terminal)
 #Step1: PX4 + Gazebo with the camera drone
1. cd ~/PX4-Autopilot
2. make px4_sitl gz_x500_mono_cam

 #Step2: Add person to the world

 #Step3: MAVROS (2nd Terminal)
1. source /opt/ros/jazzy/setup.bash
2. ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14557

 #Step4: check for connection
1. ros2 topic echo /mavros/state --once # look for: connected: true

 #Step5: Bridge the camera image into ROS2
1. gz topic -l |grep -i image
2. 
