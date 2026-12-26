set -m
source /opt/ros/foxy/setup.bash
source ~/ov_ws/install/setup.bash
pkill -f run_subscribe_msckf; pkill -f "ros2 bag record"; sleep 3
cd ~; rm -rf run3 ov_msckf_poseimu.tum
ros2 launch ov_msckf subscribe.launch.py config:=euroc_mav use_stereo:=false max_cameras:=1 </dev/null > openvins.log 2>&1 &
OV=$!
sleep 5
ros2 bag record /ov_msckf/poseimu -o run3 </dev/null > record.log 2>&1 &
REC=$!
sleep 5
echo "PLAYING: wait about 5 minutes"
ros2 bag play -r 0.5 ~/V1_01_easy
kill -INT -- -$REC; sleep 5
kill -INT -- -$OV; sleep 3
export MPLBACKEND=Agg
GT=~/ov_ws/src/open_vins/ov_data/euroc_mav/V1_01_easy.txt
evo_traj bag2 run3 /ov_msckf/poseimu --save_as_tum
evo_ape tum $GT ov_msckf_poseimu.tum -a --plot_mode xy --save_plot ate.png | tee ate.txt
evo_rpe tum $GT ov_msckf_poseimu.tum -a --delta 1 --delta_unit m --plot_mode xy --save_plot rpe.png | tee rpe.txt
cp -r run3 ov_msckf_poseimu.tum openvins.log ate* rpe* ~/share/
echo FINISHED
