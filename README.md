# DR02 Pro OpenPI Synchronous Bimanual Inference Client

[中文说明](README_CN.md)

This repository contains a lightweight ROS 2 C++ client for the DR02 Pro robot. It reads feedback from both arms and grippers and captures images from three RealSense cameras. Each RGB frame retains the recorder’s 640×480 resolution and is sent as a `uint8` CHW array of shape `(3, 480, 640)` to a remote OpenPI server over a persistent WebSocket connection.

After each `(50, 16)` action chunk is returned, the robot executes only `actions[0..9]` at 30 Hz. It then holds the target from step 10, submits the next inference request using updated camera frames, and remains stationary until the next result arrives. The client does not use rolling inference, time-step skipping, cross-chunk blending, or action ensembling, making it suitable for directly evaluating short-horizon closed-loop policy performance.

Whenever the client enters Inference mode, it first performs five warm-up requests. Each request uses newly captured camera frames and its complete output is logged, but no action is executed. Control of both arms and both grippers starts with the result for the sixth new observation.


## State Machine

```text
Startup --> Emergency
Emergency or Down -- z --> ZeroPos (3 seconds) -- s --> Inference
Inference -- e --> Emergency -- d --> Down (3 seconds)
```

- `z`: move from Emergency or Down to the three-second zero-position sequence.
- `s`: enter Inference from ZeroPos. If the three-second zero-position sequence is not yet complete, the request is queued.
- `d`: start the three-second lowering sequence from Emergency.
- `e`: enter software pose hold at any time.
- `Ctrl+C`: exit the program. To shut down normally from Inference, press `e`, then `d`, wait three seconds, and press `Ctrl+C`.

The default mode is dry-run: the client does not publish `/JOINTS_CMD` or `/gripper/position_cmd`. It controls the physical robot only when `--enable-motion` is explicitly supplied.

## Fixed Interfaces and Mappings

ROS 2 interfaces:

- Subscribe to `/JOINTS_DATA`: 31-dimensional robot feedback.
- Subscribe to `/gripper/position`: `std_msgs/msg/Int32MultiArray` carrying `[side, position]` (0 for left, 1 for right).
- Publish to `/JOINTS_CMD`: 31-dimensional position-PD commands.
- Publish to `/gripper/position_cmd`: `std_msgs/msg/Int32MultiArray` carrying `[2, left_position, right_position]` with integer positions from 0 to 1000.

The 16-dimensional state and action layout is:

```text
[left arm 7, right arm 7, left gripper 1, right gripper 1]
```

Inference input uses the live feedback from both arms and both grippers. All 16 returned action values participate in control: `action[0..6]` drives the left arm, `action[7..13]` drives the right arm, `action[14]` drives the left gripper, and `action[15]` drives the right gripper. The corresponding robot joint ranges are `/JOINTS_DATA[3..9]` for the left arm and `/JOINTS_DATA[10..16]` for the right arm.

The model's gripper range is `[0, 1]`. Each robot gripper target is computed as `1000 * (1 - model_value)`. The final command for each gripper may change by at most 50 per 30 Hz control cycle, preventing an instantaneous jump when the model switches from fully open to fully closed, or vice versa, within one chunk. The waist, legs, and neck are not controlled by the policy; in Inference mode, they remain at the positions captured on entry.

Keep this client as the sole publisher of `/JOINTS_CMD` and `/gripper/position_cmd` during operation.

## Robot Dependencies

The robot environment must provide:

- A C++17 compiler
- ROS 2 and `rclcpp`
- `drdds` (Deep Robotics message package)
- librealsense2 development files
- Boost.System / Boost.Beast


## Configure camera serial numbers before building

Connect all three RealSense cameras to the DR02 Pro robot and list their serial numbers.

```bash
rs-enumerate-devices -s
```

Identify each camera by its physical position. If the two wrist cameras have the same model,
connect them one at a time to identify their serial numbers, then reconnect all three.

Before building, replace the three placeholders in `kCameraSerials` with your own serial numbers.

| Camera position | Line in `src/camera_manager.cpp` | OpenPI field |
| --- | --- | --- |
| Left wrist | [Line 28](src/camera_manager.cpp#L28) | `cam_left_wrist` |
| Right wrist | [Line 29](src/camera_manager.cpp#L29) | `cam_right_wrist` |
| Head | [Line 30](src/camera_manager.cpp#L30) | `cam_high` |

Save the file, then follow the build commands below.

## Build

Copy the entire `dr02-pro-pi05-inference` repository directory to the robot's home directory.
The ROS 2 package is named `dr02_pro_inference`. Run these commands in the terminal where you
loaded the ROS 2 and `drdds` environment.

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

librealsense2 must be detected during configuration. If the following warning appears:

```text
librealsense2 not found: building a camera-disabled runtime
```

the resulting binary supports ROS and state-machine checks only. Install librealsense2 or load the robot’s existing installation, then rebuild.

## OpenPI policy compatibility

The client sends three 640×480 RGB images as `uint8` CHW arrays of shape `(3, 480, 640)` under `images.cam_high`, `images.cam_left_wrist`, and `images.cam_right_wrist`. In upstream OpenPI, LIBERO's example input uses HWC, and its input transform also accepts CHW and converts it to HWC. ALOHA's input transform expects CHW and converts it to HWC internally. Apply resizing and padding according to your policy's training preprocessing. [LIBERO input transform](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/libero_policy.py) · [ALOHA input transform](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/aloha_policy.py)

Use a checkpoint trained for DR02 Pro. If its input schema differs from the client's, adapt the camera keys and image layout in the server-side policy transforms configured when loading the checkpoint. The robot interface uses a 16-element `state` and requires an `actions` array of shape `(50, 16)` in the joint and gripper order documented above. [OpenPI policy loading](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/policy_config.py)

## Staged Operation

Before running any command below, switch the robot to **Upper-Body Developer Mode (上肢开发)** and confirm that the mode is active.

The commands below use `10.21.33.81` as an example IP address. Replace the value of
`--server-host` with the IP address of the machine running your OpenPI inference server.
We strongly recommend connecting the robot directly to the inference machine with an Ethernet cable long enough to reach both devices and assigning the machine's wired interface an IP address on the same subnet as the robot's existing IP address.

### 1. Validate without publishing motion commands

Confirm that no other `/JOINTS_CMD` publisher is running, then start the client:

```bash
ros2 run dr02_pro_inference inference \
  --server-host 10.21.33.81 \
  --server-port 8001 \
  --prompt "press the switch"
```

In this stage, use `z`, `s`, `e`, and `d` to validate state transitions, camera operation, and cloud round-trip time. The client will not control the robot.

The first inference request may time out. If you see `OpenPI inference timed out`, press
`e` to enter EmergencyHold, then `z` to start ZeroPos. Wait for the three-second ZeroPos
sequence to finish, then press `s` to retry inference.

### 2. Enable physical robot motion

Add `--enable-motion` only after confirming all of the following in dry-run mode:

- All three cameras report `ready`, and the image orientation and left/right wrist mapping are correct.
- The server returns `(50, 16)` with no dtype, shape, or NaN errors.
- Round-trip time and observation age are stable, and actions are not continually rejected because of latency.
- The robot's motion area is clear and the physical emergency stop is immediately accessible.
- This program is the only `/JOINTS_CMD` publisher in the system.

```bash
ros2 run dr02_pro_inference inference \
  --server-host 10.21.33.81 \
  --server-port 8001 \
  --prompt "press the switch" \
  --enable-motion
```

## Local Safety Checks

- Cloud inference runs in a dedicated thread and does not block ROS 2 feedback or control callbacks.
- The three cameras are monitored independently. If one camera produces no valid RGB frame for two consecutive seconds, only that camera is rebuilt; its stale frame cache is cleared and another attempt is made after two seconds. The other cameras are unaffected.
- Diagnostics report `cameras=ready` only when all three images are available, no frame is older than 250 ms, and the timestamps differ by no more than 80 ms.
- Every request requires image timestamps strictly newer than those sent in the previous request, preventing reuse of the same frame.
- Pending observations use a latest-only queue, so stale images do not accumulate.
- The client repeats five valid warm-up requests every time it enters Inference. Warm-up results are not executed, and every request must use camera frames captured after the preceding result was received.
- Execution begins with the sixth inference request. Every non-warm-up chunk starts at index 0 and executes exactly 10 steps.
- After step 10 finishes, the client releases the current chunk, holds the final policy target, waits for an image captured after completion, and submits the next inference request.
- Inference requests are sent while the robot is waiting. No actions are consumed while a request is in flight, and the next chunk is not prefetched.
- Actions are not skipped based on observation age. No handoff or cross-chunk ensemble is used.
- Final left- and right-arm commands retain the existing per-feedback-frame limit of `0.006 rad`; no additional velocity or acceleration trajectory filter is applied.
- Only action chunks with a matching request sequence, shape `(50, 16)`, and observation age no greater than 1000 ms are executed.
- If any inference wait exceeds `--action-timeout-ms` (1500 ms by default), the controller enters EmergencyHold.
- All runtime artifacts are written under the project's `log/` directory, not the `test/` directory used for test code and fixtures. Action-chunk JSON defaults to `log/openpi_action_chunks.json` and can be changed with `--chunk-json`.
- Complete model inputs and outputs are not printed to the terminal. Instead, they are paired by request sequence and stored as valid JSON at the path selected by `--chunk-json`. Records include image-capture, request-send, and result-receive timestamps; the prompt; the 16-dimensional state; round-trip time; observation age; `warmup`; `first_executed_step`; actual `executed_steps`; `blended_steps`; and the `50x16` action array. Input images are saved as PPM files in a sibling `_images` directory and referenced by the JSON. The JSON is overwritten on every launch.
- The program also creates a `_control.csv` file with the same prefix in the action-chunk JSON directory. It records, at 30 Hz, the active sequence, actual action index, policy targets, final commands, and live feedback for both arms, plus policy targets, ramp-limited commands, and live feedback for both grippers. For example, `openpi_action_chunks.json` produces `openpi_action_chunks_control.csv`.
- Model inputs and outputs use the full 16-dimensional layout for both arms and both grippers. Each arm uses its corresponding software position limits, and every joint command may change by at most `0.006 rad` per feedback frame.
- Joint NaN/Inf values, feedback timeouts, or motor temperatures above `110 degrees C` suppress motion or cause the controller to enter hold.

These software safeguards do not replace the robot's physical emergency stop, SDK-mode protections, or on-site safety procedures.

## ZeroPos Camera Check

While `inference` is running, it provides three read-only preview topics under `/dr02_pro_inference/` on demand. Images are not converted or published when there are no subscribers. After the robot enters ZeroPos, load the same ROS environment in a new terminal and run:

```bash
cd ~/dr02-pro-pi05-inference
source /opt/ros/humble/setup.bash
source install/setup.bash
/usr/bin/python3 test/capture_zeropos_cameras.py
```

The script waits until all three cameras have produced their first frame, records two seconds at 30 FPS, and exits automatically. The three `640x480` views are concatenated horizontally as "left wrist | head | right wrist" into a `1920x480` video saved at `log/camera_capture_YYYYMMDD_HHMMSS.avi`. The script creates `log/` automatically. The video uses uncompressed RGB, occupies approximately 166 MB, and requires neither `ffmpeg`, OpenCV, nor any other additional Python package.

## Protocol-Only Tests

The C++ / OpenPI protocol can be tested on a computer without ROS 2, `drdds`, or RealSense:

```bash
cmake -S . -B build-protocol \
  -DDR02_PRO_INFERENCE_BUILD_RUNTIME=OFF -DBUILD_TESTING=ON
cmake --build build-protocol -j
ctest --test-dir build-protocol --output-on-failure
```
