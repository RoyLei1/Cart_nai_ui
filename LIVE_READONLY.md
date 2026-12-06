# Cart UI 实车只读预览

默认 `python3 app.py` 仍然是模拟模式。实车预览沿用现有画布和车身示意图。
浏览器只读 Flask 的 `/api/map`、`/api/config`、`/api/state`。
实车模式的目标确认、取消、停止和模拟接口返回 HTTP 405。
ROS 节点订阅现有话题并读取 TF。它不发送导航请求，也不接管速度、相机、RViz 或传感器驱动。

## 1. 确认正在运行的 ROS 图

在 Jetson 新终端，使用与队友相同的 ROS 环境和 ROS_DOMAIN_ID。

```bash
source /opt/ros/jazzy/setup.bash
cd ~/cart-ui-preview
mkdir -p ~/jetson-test-logs
bash inspect_ros.sh map odom base_link | tee ~/jetson-test-logs/cart-ui-ros-inventory.log
```

| 确认项 | 对应数据 | 证据 |
| --- | --- | --- |
| 地图 | 现有 `nav_msgs/msg/OccupancyGrid`，常见 `/map` | 检查发布者、QoS、地图 frame、分辨率及 origin |
| 定位 | `map → odom` | AMCL、SLAM 或现有定位节点产生的 TF |
| 底盘位姿 | `odom → base_link` 或团队实际 base frame | 有连续而且本次有时间戳的 TF |
| 全局车位与朝向 | `map → base_link` | UI 从 TF 取 x、y 和 yaw |
| 速度 | 现有 `nav_msgs/msg/Odometry`，常见 `/odom`、`/odometry/filtered` | `child_frame_id` 匹配 base frame，`twist` 是里程计估计 |
| 计划线与任务结果 | 已存在的 `nav_msgs/msg/Path`、action status | 计划线需和地图同 frame。任务结果可先用 CLI 观察 |
| 电池 | 现有 `sensor_msgs/msg/BatteryState`，或下面的电池文件 | 确认发布者、时间戳、单位及数据来源 |

根据清单替换下面的示例话题。地图只打印元数据，避免打印所有像素。
如果地图端点是 VOLATILE，把采样命令里的 durability 改为 volatile，启动加 `--map-volatile`。

```bash
ros2 topic info /map -v
timeout 8s ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info --qos-durability transient_local
ros2 topic info /odom -v
timeout 8s ros2 topic echo /odom nav_msgs/msg/Odometry --once --qos-reliability best_effort
ros2 action info /navigate_to_pose
```

检查 TF 的 `tf2_echo` 由 timeout 自动结束。只收到 LiDAR、相机、IMU 或轮速，
或者只有 `odom → base_link`，都不足以得出全局地图上的位置。
请用现场熟悉的位置和车身朝向核对结果，确认 TF 的车头轴与画布上的车头一致。
界面使用已部署的地图发布者。地图 origin 支持平面旋转。
实车使用 Jetson 系统时间检查 TF/里程计时间戳，停更两秒时清掉当前数值。
续航、电量和停稳状态均以对应来源的实际数据为准。

## 2. 独立启动预览

本地预览进程只监听 Jetson 的 127.0.0.1:18080。用 `ss -ltn 'sport = :18080'`
确认端口空闲。已有仿真 UI 和队友的 ROS 进程可以继续运行。
如果当前 Python 缺少 Flask 或 NumPy，在本目录创建仅预览使用的依赖环境。

```bash
cd ~/cart-ui-preview
python3 -c 'import flask, numpy, rclpy, tf2_ros'
```

如果缺的是 Flask 或 NumPy：

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -c 'import flask, numpy, rclpy, tf2_ros'
```

首次可用手工样本验证网页的电池字段。这条命令写入一次有时间戳的样本，
网页会标为 Manual snapshot。以后用新的实时样本覆盖这个文件即可。

```bash
printf '%s\n' '{"source":"Phone app","voltage_v":25.8,"current_a":0,"power_w":0,"temperature_c":20}' |
  python3 battery_telemetry.py ~/cart-battery.json --manual
bash run_live.sh --battery-file ~/cart-battery.json
```

如果已经确认实际 ROS 电池话题，则可直接走 ROS。按已确认话题名替换示例。

```bash
bash run_live.sh --map-topic /map --base-frame base_link --odom-topic /odometry/filtered --battery-topic /battery_state
```

仅确认已有 `nav_msgs/Path` 且 frame 与地图一致时，可追加 `--path-topic /plan`。
这条计划线五秒未更新会隐藏。若团队已运行 Nav2 并确认标准 action status 话题，
可追加 `--nav-status-topic /navigate_to_pose/_action/status`，显示最新目标的实际状态。
实测轨迹和车头朝向来自 TF。界面不会从零速度推断“已到达”。
浏览器每约 250 ms 获取一次短状态。栅格改变时才发送更新的地图。

Jetson 本机访问 `http://127.0.0.1:18080`。Mac 可通过另一个 SSH 隧道访问：

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:18080:127.0.0.1:18080 me4054@10.131.238.66
```

在 Mac 的浏览器打开 `http://127.0.0.1:18080`。只停止预览时，在启动 `run_live.sh` 的终端按 Ctrl+C。

## 3. 自动电池遥测

Jetson 的 `tegrastats VDD_IN` 是模块功耗。整车电池卡需要 BMS 或电池侧仪表数据。

### Jetson 直接从支持 Beken 协议的电池读取 BLE

项目包含独立的 `ble_battery_read.py`。它只发送已知的 Beken 状态查询。
先在手机 App 记下当前包电压、电流、SOC、温度和单体数量，再从手机 App 断开该电池的蓝牙连接，
让 Jetson 接手。下面用当前车的电池名称尾号 `C03244` 作例子。换电池时按实际设备名或地址修改。

```bash
cd ~/cart-ui-preview
python3 -m venv ~/cart-bms-venv
~/cart-bms-venv/bin/python -m pip install 'bleak>=0.22,<4'
bluetoothctl show
~/cart-bms-venv/bin/python ble_battery_read.py scan C03244
~/cart-bms-venv/bin/python ble_battery_read.py inspect C03244
```

核对设备身份和 `FFE0`、`FFE1` 通知以及 `FFE2` 查询通道后，再试读一帧。
如果在手机 App 确认是八个单体，可以给读取命令加 `--cells 8`。

```bash
~/cart-bms-venv/bin/python ble_battery_read.py once C03244
```

核对首帧的电压、SOC 和温度与手机读数一致后，再开始约每两秒一次的持续采集。
在另一个终端保持 `bash run_live.sh --battery-file ~/cart-battery.json` 运行。

```bash
~/cart-bms-venv/bin/python ble_battery_read.py watch C03244 |
  python3 battery_telemetry.py ~/cart-battery.json
```

网页上的读数来源应显示为 BLE BMS，`observed_at` 应持续更新。断开时，采集终端会报错，
网页会标示最近一条读数已过期。蓝牙服务不匹配或首帧无效时，先记录铭牌型号和固件版本，
再确认厂家支持的 Linux SDK、只读 BLE 协议或网关。

[Beken 状态协议参考实现](https://github.com/mkeguy106/bmsmon/blob/main/android/app/src/main/java/dev/joely/bmsmon/ble/BmsProtocol.kt)

### 接收已有网关或另一台 Jetson 的电池读数

若现有厂家网关能持续导出读数，让网关每秒输出一个 NDJSON 对象，字段使用 V、A、W、°C 和 Ah，
放电电流使用负值。 `soc_pct` 使用 0–100。 `observed_at` 使用实际采样的 Unix 秒。
不要给过期缓存填当前时间。字段未知时省略。支持 `voltage_v`、`current_a`、`power_w`、`soc_pct`、
`temperature_c`、`remaining_ah`、`full_capacity_ah`、`min_cell_v`、`max_cell_v`、`status`、`health`。
本机读取可将已验证的输出交给 `python3 battery_telemetry.py ~/cart-battery.json`。

如果电池数据已经进了另一台 Jetson 的 ROS 图，可以让两台 Jetson 在适用的同一 ROS 网络
共享这个话题。也可以把本预览包传到两台机器，并在另一台 Jetson 上通过一条 SSH 连接
发送精简 JSON。替换实际话题与地址。先让两台 Jetson 的时间同步。

```bash
# 在有 BatteryState 的那台 Jetson 上执行
source /opt/ros/jazzy/setup.bash
cd ~/cart-ui-preview
python3 ros_battery_stream.py /battery_state |
  ssh me4054@10.131.238.66 'python3 ~/cart-ui-preview/battery_telemetry.py ~/cart-battery.json'
```

网页 Jetson 运行 `bash run_live.sh --battery-file ~/cart-battery.json`。
接收端原子替换样本文件，按实际读数时间显示。超过八秒标成旧数据。

## 4. 实车导航进度的后续接口

模拟版的点击、请求停车建议和确认仍可以在模拟模式下演示。
后续给实车开放控制时，操作员选点应用最终导航地图的坐标系，停车决策由有实车 footprint
和障碍物信息的团队导航节点负责。导航任务通常走 Nav2 NavigateToPose 或团队停车 action。
应由现有导航 action 给出接受、执行、取消和完成，实际位置、朝向、速度继续来自 TF 和里程计。
目标朝向和实测停止朝向可以分别显示。需完成独立的实车控制验收后再开放。
