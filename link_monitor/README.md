# link_monitor

A terminal tool that warns you **before** the base station ↔ rover link drops.

It checks three signals and reports the worst one as `OK`, `WEAK`, `CRITICAL` or `LOST`:

| Signal | What it measures | Needs |
|---|---|---|
| Wi-Fi | local signal strength (dBm), bitrate, and **trend** ("falling 1.6 dB/s, CRITICAL in ~6s") | a local wireless interface (`iw`, `/proc/net/wireless` or `nmcli`) |
| Ping | RTT, jitter, loss over the last 5 s, time since last reply | `--host <other end>` |
| ROS topic | rate and age of a topic, e.g. `/rover/gui/heartbeat` (4 Hz) or `cmd_vel` (20 Hz) | `--ros` and a sourced ROS 2 env |

When the level gets worse it prints a banner, and at CRITICAL or LOST it also rings the terminal bell.
With `--ros` it publishes the full status as JSON on `/comms/link_status` (`std_msgs/String`, about 2 Hz), so the GUI can subscribe to it later.

## Run

```bash
colcon build --packages-select link_monitor && source install/setup.bash

# Base station: watch my Wi-Fi + ping the rover + watch the rover's heartbeat topic
ros2 run link_monitor link_monitor --host <ROVER_IP> --ros

# Rover: watch its Wi-Fi + ping the base + watch the drive commands actually arriving
ros2 run link_monitor link_monitor --host <BASE_IP> --ros \
    --topic /diff_drive_controller/cmd_vel_unstamped --topic-type geometry_msgs/msg/Twist

# No ROS needed: it's plain Python
python3 link_monitor/link_monitor.py --host <ROVER_IP>

# Record a test run
ros2 run link_monitor link_monitor --host <ROVER_IP> --ros --log range_test_1.csv
```

Useful flags: `--iface wlp2s0`, `--no-wifi`, `--changes-only`, `--quiet`, `--period 0.5`. Run `--help` for all thresholds.

If the link goes through an external radio (an Ethernet bridge such as a Ubiquiti), the laptop has no Wi-Fi signal to read.
In that case use `--no-wifi` and rely on ping and the topic, or query the radio itself (left for later).

## Default thresholds

| Metric | WEAK | CRITICAL | LOST |
|---|---|---|---|
| Signal | ≤ −67 dBm | ≤ −75 dBm | interface not associated |
| Signal trend | falling > 0.5 dB/s *and* will reach −75 dBm within 15 s | | |
| Packet loss (5 s window) | ≥ 5 % | ≥ 20 % | |
| RTT (avg) | ≥ 60 ms | ≥ 150 ms | |
| Ping silence | | ≥ 0.5 s (= `cmd_vel_timeout`, so the rover is about to stop) | ≥ 3 s |
| Topic age | ≥ 0.5 s | ≥ 1.0 s | ≥ 3 s |

These are starting guesses. Tune them from the range test in [TEST_PLAN.md](TEST_PLAN.md).
