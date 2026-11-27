# D435i 双目惯性标定接入 VINS-Fusion

`ros2 launch bringup vio_d435i.launch.py` 使用本目录下的三份配置。日常采集和标定都用 `640×480 @ 30 Hz` 左右红外图、关闭红外投射器，陀螺仪 `200 Hz`、加速度计 `100 Hz`，线性插值合成 `/d435i/imu`。

## 标定文件和参数换算

| 标定文件 | 写入 VINS 的内容 |
| --- | --- |
| `~/d435i_stereo_calibration-camchain.yaml` | 左右目是 `pinhole-radtan`，与联合标定结果中的内参一致。把 `cam0` 写入 [`left.yaml`](left.yaml)，把 `cam1` 写入 [`right.yaml`](right.yaml)。`model_type` 用 `PINHOLE`，内参顺序为 `[fx, fy, cx, cy]`，畸变顺序为 `[k1, k2, p1, p2]`。 |
| `~/d435i_stereo_imu_calibration-camchain-imucam.yaml` | Kalibr 的 `T_cam_imu` 把 IMU 坐标转到相机坐标，VINS 的 `body_T_cam0` 和 `body_T_cam1` 需要相反方向。分别对两份 `T_cam_imu` 取逆，再按行写入主 YAML 的 `!!opencv-matrix`。左目 `timeshift_cam_imu` 填入 `td`，符号保持为正，满足 `t_imu = t_left + td`。 |
| `~/imu.yaml` | 从 Allan 结果读取加速度和陀螺仪的连续时间白噪声密度与 bias 随机游走系数，按下面的规则初始化 VINS 的四个噪声参数。 |

两份外参反算出的双目基线约 `49.86 mm`。左目偏移 `td = 0.004747992755992691 s`，与右目偏移相差约 `3.8 µs`。首次验证使用固定的标定值，主配置里的 `estimate_extrinsic` 和 `estimate_td` 都设为 `0`。 [Kalibr YAML 参数约定](https://github.com/ethz-asl/kalibr/wiki/yaml-formats)

当前分支的 VINS 预积分直接使用离散样本白噪声和每步 bias 驱动噪声。以合成 IMU 的名义间隔 `Δt = 1/200 s` 初始化，四项都用 Allan 系数除以 `√Δt`。对于随机游走，VINS 会再乘以实际步长积分到 bias，使每步的标准差约为 Allan 系数乘以 `√Δt`。加速度经过线性插值，这些数值是初始权重。 [Kalibr IMU 噪声模型](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model)

| VINS 字段 | Allan 字段 | VINS 初始值 |
| --- | --- | ---: |
| `acc_n` | `accelerometer_noise_density` | `0.0176322068` |
| `gyr_n` | `gyroscope_noise_density` | `0.0035781799` |
| `acc_w` | `accelerometer_random_walk` | `0.0013108432` |
| `gyr_w` | `gyroscope_random_walk` | `0.0001377218` |

## 启动和检查

从工作区构建以刷新 `share/vins/config/realsense_d435i/` 中的安装副本。然后在想保存 `vio.csv` 的目录中启动。

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vins bringup
source install/setup.bash
mkdir -p ~/vins_output
cd ~/vins_output
ros2 launch bringup vio_d435i.launch.py
```

缓慢转动和平移相机，等终端出现 `Initialization finish!` 后查看 `/odometry`。`/image_track` 可以用来检查特征跟踪。回放标定包时，可单独用 `ros2 run vins vins_node <主 YAML 的绝对路径>` 启动估计器，再回放包里的三路 `/d435i/...` 数据。
