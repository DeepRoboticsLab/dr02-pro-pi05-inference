# DR02 Pro OpenPI 双臂同步推理客户端

[English](README.md)

这是用于 DR02 Pro 机器人的精简 ROS 2 C++ 客户端。它读取双臂和双夹爪的反馈，并采集三台
RealSense 相机的图像。每帧 RGB 图像保留数采端的 640×480 分辨率，以 `(3, 480, 640)` 的
`uint8` CHW 数组通过持久 WebSocket 连接发送给云端 OpenPI。每个 `(50,16)` 动作块返回后，
机器人只以 30 Hz 执行 `actions[0..9]`，随后保持第 10 步目标，
使用更新后的相机帧提交下一次推理，并在结果返回前保持不动。不进行滚动推理、时间跳步、跨 chunk
融合或动作集成，便于直接测试模型短时闭环性能。
每次进入 Inference 后先完成 5 次冷启动预热推理：使用逐次更新的新相机帧，记录完整输出但不执行；
第 6 次新观测的推理结果才开始同时控制左右臂和左右夹爪。


## 状态机

```text
启动 ──> Emergency
Emergency 或 Down ── z ──> ZeroPos（3 秒）── s ──> Inference
Inference ── e ──> Emergency ── d ──> Down（3 秒）
```

- `z`：从 Emergency/Down 进入三秒回零。
- `s`：从 ZeroPos 进入推理；回零未满三秒时会排队等待。
- `d`：从 Emergency 进入三秒放下状态。
- `e`：任意时刻进入软件姿态保持。
- `Ctrl+C`：退出程序。从 Inference 正常退出时，先按 `e`，再按 `d`，等待三秒后按 `Ctrl+C`。

默认是 dry-run，不会发布 `/JOINTS_CMD` 或 `/gripper/position_cmd`。只有明确增加
`--enable-motion` 才会控制真机。

## 固定接口和映射

ROS 2：

- 订阅 `/JOINTS_DATA`：31 维机器人反馈。
- 订阅 `/gripper/position`，消息类型为 `std_msgs/msg/Int32MultiArray`，载荷为 `[侧别, 位置]`（0 为左，1 为右）。
- 发布 `/JOINTS_CMD`：31 维位置 PD 指令。
- 发布 `/gripper/position_cmd`，消息类型为 `std_msgs/msg/Int32MultiArray`，载荷为 `[2, 左位置, 右位置]`，位置取 0 到 1000 的整数。

16 维状态和动作顺序：

```text
[左臂7, 右臂7, 左夹爪1, 右夹爪1]
```

推理输入直接使用两条手臂和两个夹爪的真实反馈。模型返回的 16 维动作全部参与控制：左臂使用
`action[0..6]`、右臂使用 `action[7..13]`，左夹爪使用 `action[14]`、右夹爪使用
`action[15]`。机器人关节对应关系为左臂 `/JOINTS_DATA[3..9]`、右臂
`/JOINTS_DATA[10..16]`。

模型夹爪范围是 `[0,1]`，左右机器人夹爪目标均为 `1000 × (1 - 模型值)`；每个夹爪的最终命令
在每个 30 Hz 控制周期最多变化 50，避免模型在单个 chunk 内从开到关或从关到开时产生瞬时跳变。
腰部、腿和颈部不由策略控制，在 Inference 中保持进入状态时的位置。

运行本程序时，仅由本程序发布 `/JOINTS_CMD` 和 `/gripper/position_cmd`。

## 机器人端依赖

需要机器人交付环境已经具备：

- C++17 编译器
- ROS 2 和 `rclcpp`
- `drdds`（Deep Robotics 消息包）
- librealsense2 开发包
- Boost.System / Boost.Beast


## 编译前配置相机序列号

把三台 RealSense 相机接到 DR02 Pro 机器人，在机器人端查看序列号。

```bash
rs-enumerate-devices -s
```

按实际安装位置区分相机。若左右腕相机型号相同，可以逐台接入确认对应的序列号，再接回全部三台。

编译前，在 `kCameraSerials` 中把三个占位值替换为你自己的相机序列号。

| 相机位置 | `src/camera_manager.cpp` 行号 | OpenPI 字段 |
| --- | --- | --- |
| 左腕 | [第 28 行](src/camera_manager.cpp#L28) | `cam_left_wrist` |
| 右腕 | [第 29 行](src/camera_manager.cpp#L29) | `cam_right_wrist` |
| 头部 | [第 30 行](src/camera_manager.cpp#L30) | `cam_high` |

填完后保存文件，再执行下方的编译命令。

## 编译

把整个 `dr02-pro-pi05-inference` 仓库目录复制到机器人的用户主目录。
ROS 2 包名为 `dr02_pro_inference`。在已加载 ROS 2 和 `drdds` 环境的终端执行以下命令。

```bash
cd ~/dr02-pro-pi05-inference

colcon build \
  --base-paths . \
  --packages-select dr02_pro_inference \
  --cmake-clean-cache \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DDR02_PRO_INFERENCE_BUILD_RUNTIME=ON && source install/setup.bash
```

配置阶段必须看到 librealsense2 被找到。如果出现：

```text
librealsense2 not found: building a camera-disabled runtime
```

此时生成的程序只支持 ROS 和状态机检查。安装 librealsense2 或加载机器人上已有的安装，再重新编译。

## OpenPI 策略兼容性

客户端发送三路 640×480 RGB 图像，格式为形状 `(3, 480, 640)` 的 `uint8` CHW 数组，字段为 `images.cam_high`、`images.cam_left_wrist` 和 `images.cam_right_wrist`。OpenPI 的 LIBERO 示例使用 HWC，其输入变换也接受 CHW 并转为 HWC。ALOHA 的输入变换接收 CHW，并在内部转为 HWC。缩放和补边按所用策略的训练预处理执行。 [LIBERO 输入变换](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/libero_policy.py) · [ALOHA 输入变换](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/aloha_policy.py)

请加载针对 DR02 Pro 训练的 checkpoint。如果策略输入格式与客户端不同，在服务端加载 checkpoint 时配置策略变换，适配相机字段与图像布局。机器人侧发送 16 维 `state`，要求返回形状为 `(50, 16)` 的 `actions`，关节和夹爪的顺序见上文。 [OpenPI 策略加载](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/policy_config.py)

## 分阶段运行

运行下方任何命令前，先将机器人切换到 **“上肢开发”模式**，确认模式切换完成后再继续。

下方命令中的 `10.21.33.81` 是示例 IP。运行前，将 `--server-host` 的值替换为运行 OpenPI
推理服务端的机器 IP。
强烈建议用一根足够长的网线直连机器人和推理机，并将推理机有线网口的 IP 配置在与机器人原有 IP 相同的网段。

### 1. 只检查，不发布动作

确认没有其他 `/JOINTS_CMD` 发布者，然后运行：

```bash
ros2 run dr02_pro_inference inference \
  --server-host 10.21.33.81 \
  --server-port 8001 \
  --prompt "press the switch"
```

这个阶段可以按 `z/s/e/d` 检查状态流转、相机和云端 RTT，但不会控制机器人。

首次推理较容易超时。如果终端显示 `OpenPI inference timed out`，先按 `e` 进入 EmergencyHold，
再按 `z` 进入 ZeroPos。等待 3 秒归零流程完成后，按 `s` 重新开始推理。

### 2. 真机动作

只有在 dry-run 中确认以下条件后，才增加 `--enable-motion`：

- 三台相机全部显示 `ready`，画面方向和左右腕映射正确。
- 云端返回 `(50,16)`，没有 dtype/shape/NaN 报错。
- RTT 和 observation age 稳定，动作不会因延迟被持续丢弃。
- 机器人动作空间清空，实体急停可立即触及。
- 系统中只有本程序一个 `/JOINTS_CMD` 发布者。

```bash
ros2 run dr02_pro_inference inference \
  --server-host 10.21.33.81 \
  --server-port 8001 \
  --prompt "press the switch" \
  --enable-motion
```

## 本地保护

- 云端推理运行在独立线程，不阻塞 ROS 2 反馈和控制回调。
- 三台相机独立监控；任一相机连续两秒没有有效 RGB 帧时，仅重建该相机，清空其旧缓存并在两秒后重试。其他相机不受影响。
- 只有三路图像均存在、帧龄不超过 250 ms 且相互时间差不超过 80 ms 时，诊断才显示 `cameras=ready`。
- 每次请求都要求图像时间戳严格新于上一次已发送图像，避免重复使用同一帧。
- 待发送观测采用 latest-only 队列，不累计过期图像。
- 每次进入 Inference 都重新完成 5 次有效预热推理；预热结果不执行，每次都要求使用上一轮返回之后采集的新相机帧。
- 预热完成后，第 6 次推理开始执行；所有非预热 chunk 固定从索引 0 开始并只执行 10 步。
- 第 10 步执行完成后释放当前 chunk，保持最后策略目标，并等待一张完成时刻之后采集的新图像，再提交下一次推理。
- 推理请求在机器人等待阶段发送；请求在途期间不消费任何动作，也不会预取下一 chunk。
- 不使用 observation age 跳过动作，不进行 handoff 或跨 chunk ensemble。
- 左右臂目标保留原有每反馈帧 `0.006 rad` 的最终命令限制，不叠加速度或加速度轨迹滤波。
- 只有请求序号匹配、形状为 `(50,16)` 且观测年龄不超过 1000 ms 的动作块才会执行。
- 任一次推理等待超过 `--action-timeout-ms`（默认 1500 ms）都会进入 EmergencyHold。
- 所有运行产物统一写入项目的 `log/`，不写入存放测试代码和夹具的 `test/`。动作块 JSON 默认路径为 `log/openpi_action_chunks.json`，也可通过 `--chunk-json` 修改。
- 完整模型输入与输出不会打印到终端，而是按请求序号配对保存到 `--chunk-json` 指定的合法 JSON；其中包含图像采集/请求发送/结果接收时间戳、prompt、16 维状态、RTT、观测年龄、`warmup`、`first_executed_step`、实际 `executed_steps`、`blended_steps` 和 `50×16` 动作。实际输入图像以 PPM 保存到同名 `_images` 目录并由 JSON 引用；每次启动会覆盖 JSON。
- 程序还会在 chunk JSON 同目录生成同名前缀的 `_control.csv`，以 30 Hz 记录活动 sequence、实际动作索引、左右臂策略目标/最终命令/真实反馈，以及左右夹爪策略目标/渐变命令/真实反馈。例如 `openpi_action_chunks.json` 对应 `openpi_action_chunks_control.csv`。
- 模型输入和输出均使用完整双臂、双夹爪 16 维布局；左右臂分别使用对应的软件位置限位，并且每个关节在每反馈帧最多变化 `0.006 rad`。
- 关节 NaN/Inf、反馈超时和电机温度超过 `110 °C` 会抑制动作或进入保持。

这些软件保护不能替代机器人实体急停、SDK 模式保护和现场人员安全流程。

## ZeroPos 相机位置检查

`inference` 运行后会在 `/dr02_pro_inference/` 下按需提供三路只读预览话题。没有订阅者时不会转换或发布图像。机器人进入
ZeroPos 后，在新终端加载同一个 ROS 环境并运行：

```bash
cd ~/dr02-pro-pi05-inference
source /opt/ros/humble/setup.bash
source install/setup.bash
/usr/bin/python3 test/capture_zeropos_cameras.py
```

脚本会等三路相机全部收到首帧，再以 30 FPS 采集两秒并自动退出。三个 `640×480` 视角按照
“左腕｜头部｜右腕”横向拼接为 `1920×480`，视频保存在
`log/camera_capture_YYYYMMDD_HHMMSS.avi`。脚本会自动创建 `log/`。视频采用无压缩 RGB 格式，约 166 MB，不依赖
`ffmpeg`、OpenCV 或其他额外 Python 包。

## 仅验证协议层

没有 ROS 2、drdds 或 RealSense 的电脑也可以验证 C++/OpenPI 协议：

```bash
cmake -S . -B build-protocol \
  -DDR02_PRO_INFERENCE_BUILD_RUNTIME=OFF -DBUILD_TESTING=ON
cmake --build build-protocol -j
ctest --test-dir build-protocol --output-on-failure
```
