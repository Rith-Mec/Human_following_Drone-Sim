
# Prerequisite
1. Ubuntun OS (24.04)
2. ROS2 Jazzy

# I. Install MAVROS and the Gazebo bridge
1. sudo apt install ros-jazzy-mavros ros-jazzy-mavros-extras
2. sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
3. sudo apt install ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-image
4. sudo apt install ros-jazzy-rqt-image-view python3-venv python3-colcon-common-extensions

# II. Install PX4 SITL
1. git clone https://github.com/PX4/PX4-Autopilot.git --recursive
2. bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
3. cd ~/PX4-Autopilot
4. make px4_sitl gz_x500_mono_cam      # gazebo with PX4 SITL

# III. Install QGroundControl
 # A. Install the libraries it needs
1. sudo apt install -y libfuse2 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0
2. sudo usermod -aG dialout "$(id -un)"

 # B. Download the Appimage
1. cd ~/Downloads
2. wget https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl-x86_64.AppImage
3. chmod +x QGroundControl-x86_64.AppImage
4. ./QGroundControl-x86_64.AppImage

# IV. Python environment for YOLO
1. python3 -m venv ~/track_env --system-site-packages
2. source ~/track_env/bin/activate
3. pip install ultralytics lap
4. pip install "setuptools<80"      # keeps colcon working
5. deactivate

# V. Create ROS2 Package and add the files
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

# VI. Build (in the plain terminal, not inside the venv)
1. source /opt/ros/jazzy/setup.bash
2. cd ~/ros2_ws
3. colcon build --packages-select drone_control --symlink-install
4. source install/setup.bash
5. ros2 pkg executables drone_control    #should list: follower, offboard_square
 
 #with "--symlink-install", later edits to the Python files take affect without rebuilding. You only need to rebuild after adding files or changing "setup.py"

# VII. Run the Simulation
 #Step1: PX4 + Gazebo with the camera drone (1st Terminal)
1. cd ~/PX4-Autopilot
2. make px4_sitl gz_x500_mono_cam

 #Step2: Add person to the world

 #Step3: QGroundControl
1. cd ~/Download
2. ./QGroundControl-x86_64.AppImage

 #Step3: MAVROS (2nd Terminal)
1. source /opt/ros/jazzy/setup.bash
2. ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14557

 #Step4: check for connection
1. ros2 topic echo /mavros/state --once # look for: connected: true

 #Step5: Bridge the camera image into ROS2 (3rd Terminal)
1. gz topic -l |grep -i image  #find the Gazebo camera topic
2. CAM=<-------->    #put the Gazebo camera topic
3. source /opt/ros/jazzy/setup.bash
4. ros2 run ros_gz_image image_bridge $CAM
5. ros2 topic list |grep image

 #Step6: Launch Follower.launch.py
   #A. Check detection first, with no motion (4th Terminal)
1. source /opt/ros/jazzy/setup.bash
2. source ~/ros2_ws/install/setup.bash
3. export PYTHONPATH=$HOME/track_env/lib/python3.12/site-packages:$PYTHONPATH
4. ros2 launch drone_control follower.launch.py image_topic:=<the topic name>  #put the ROS2 image topic that the same as Gazebo camera topic

    #B. Calibrate the following distance
1. Put the person at the distance where you want the drone to stop.
2. Read 'h' in the status line, and set it as 'desired_height' in 'follower.launch.py'. A smaller 'h' means farther away.

    #C. Fly
 1. ros2 launch drone_control follower.launch.py image_topic:=<the topic name> enable_motion:=true  #in the 4th terminal
 2. ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'OFFBOARD'}"  #in the 5th terminal
