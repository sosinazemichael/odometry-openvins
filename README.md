# Visual-inertial odometry: OpenVINS on EuRoC V1_01_easy

Sosina Zemichael, UGR/4010/16, combination 21.

## Setup
- MacBook Pro (Apple silicon), Docker 29.10.2
- Image `tiryoh/ros2-desktop-vnc:foxy` (Ubuntu 20.04 arm64, ROS 2 Foxy)
- OpenVINS https://github.com/rpng/open_vins, commit date 2025.11.30
- evo 1.31.1, rosbags 0.9.23, Ceres 1.14.0

## Reproduce
1. Download V1_01_easy.zip from https://huggingface.co/datasets/pepijn223/euroc-mirror into `~/ros_share`, with `scripts/make_bag.py`.
2. Start the container:

       docker run --name odom -p 6080:80 --security-opt seccomp=unconfined --shm-size=512m -v ~/ros_share:/home/ubuntu/share tiryoh/ros2-desktop-vnc:foxy

3. Open http://127.0.0.1:6080, then in a second terminal run `docker exec -it -u ubuntu odom bash`.
4. Install and build:

       sudo apt update
       sudo apt install -y git unzip python3-pip python3-opencv libeigen3-dev libboost-all-dev libceres-dev ros-foxy-cv-bridge ros-foxy-image-transport ros-foxy-rosbag2 ros-foxy-rosbag2-storage-default-plugins
       source /opt/ros/foxy/setup.bash
       export PATH=$HOME/.local/bin:$PATH
       mkdir -p ~/ov_ws/src && cd ~/ov_ws/src
       git clone https://github.com/rpng/open_vins.git
       cd ~/ov_ws && MAKEFLAGS=-j1 colcon build --executor sequential
       pip3 install evo "rosbags<0.10" "python-dateutil>=2.8.2"

5. Make the bag:

       unzip -q ~/share/V1_01_easy.zip -d ~/euroc_raw
       python3 ~/share/make_bag.py ~/euroc_raw ~/V1_01_easy

6. For RViz, in a terminal on the browser desktop:

       rviz2 -d ~/ov_ws/src/open_vins/ov_msckf/launch/display_ros2.rviz

7. Run and evaluate: copy `scripts/run.sh` to `~/ros_share`, then `bash ~/share/run.sh`.

## Results (mono + IMU, SE(3) alignment)
| Metric | RMSE (m) |
|---|---|
| ATE | 0.064 |
| RPE per 1 m | 0.022 |

Scripts were written with help from an AI assistant (Claude).
