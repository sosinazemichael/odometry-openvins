set -m
source /opt/ros/foxy/setup.bash
source ~/ov_ws/install/setup.bash
export PATH=$HOME/.local/bin:$PATH
cd ~; rm -rf phone_bag phone_out phone_config phone_est.tum
python3 ~/share/phone_bag.py ~/share/loop ~/phone_bag || exit 1

# configuration: start from EuRoC, replace the camera and IMU values
cp -r ~/ov_ws/src/open_vins/config/euroc_mav ~/phone_config
cd ~/phone_config
cat > kalibr_imucam_chain.yaml <<'Y'
%YAML:1.0

cam0:
  T_imu_cam:
    - [0.0, -1.0, 0.0, 0.0]
    - [-1.0, 0.0, 0.0, 0.0]
    - [0.0, 0.0, -1.0, 0.0]
    - [0.0, 0.0, 0.0, 1.0]
  cam_overlaps: []
  camera_model: pinhole
  distortion_coeffs: [0.09286, -0.18468, -0.00046, 0.00082]
  distortion_model: radtan
  intrinsics: [962.36, 961.96, 624.95, 348.78]
  resolution: [1280, 720]
  rostopic: /cam0/image_raw
Y
sed -i -E 's/^( *accelerometer_noise_density:).*/\1 2.0e-2/; s/^( *accelerometer_random_walk:).*/\1 3.0e-3/; s/^( *gyroscope_noise_density:).*/\1 2.0e-3/; s/^( *gyroscope_random_walk:).*/\1 2.0e-4/' kalibr_imu_chain.yaml
sed -i -E 's/^(try_zupt:).*/\1 true/; s/^(init_imu_thresh:).*/\1 0.6/' estimator_config.yaml

cd ~
ros2 launch ov_msckf subscribe.launch.py config_path:=$HOME/phone_config/estimator_config.yaml use_stereo:=false max_cameras:=1 </dev/null > phone_openvins.log 2>&1 &
OV=$!
sleep 5
ros2 bag record /ov_msckf/poseimu -o phone_out </dev/null > phone_record.log 2>&1 &
REC=$!
sleep 5
echo "PLAYING (half speed)"
ros2 bag play -r 0.5 ~/phone_bag
kill -INT -- -$REC; sleep 5
kill -INT -- -$OV; sleep 3
cp phone_openvins.log ~/share/

evo_traj bag2 phone_out /ov_msckf/poseimu --save_as_tum || { echo "NO TRAJECTORY"; exit 1; }
mv ov_msckf_poseimu.tum phone_est.tum
python3 - <<'P'
import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p = np.loadtxt('phone_est.tum')[:, 1:4]
length = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
end = np.linalg.norm(p[-1] - p[0])
text = f'poses {len(p)}\npath length {length:.2f} m\nend-point error {end:.2f} m\ndrift {100*end/length:.2f} %\n'
print(text)
open('phone_result.txt', 'w').write(text)
plt.plot(p[:, 0], p[:, 1]); plt.plot(*p[0, :2], 'go', label='start'); plt.plot(*p[-1, :2], 'rx', label='end')
plt.axis('equal'); plt.xlabel('x (m)'); plt.ylabel('y (m)'); plt.legend(); plt.savefig('phone_path.png', dpi=150)
P
cp -r phone_est.tum phone_result.txt phone_path.png phone_config ~/share/
echo FINISHED
