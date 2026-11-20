# Comms-loss test plan & results

**Safety first:** run T3–T10 with the **wheels off the ground** (rover on a stand) and a hand on the **physical E-stop**.
Run `link_monitor` with `--log` on the base station for every test, and keep the CSV files.

Setup: start the backend on the rover and the frontend on the base station.
On the base station run `ros2 run link_monitor link_monitor --host <ROVER_IP> --ros --log T<n>.csv`.
If you can, also run it on the rover with `--topic /diff_drive_controller/cmd_vel_unstamped --topic-type geometry_msgs/msg/Twist`.

## What the current code should do (from code review)

- The drive commands (`cmd_vel`) are the base → rover heartbeat. `joy_node` autorepeats at 20 Hz, and `ps4_teleop` republishes every joy message.
- `diff_drive_controller` has `cmd_vel_timeout: 0.5`. If no command arrives for 0.5 s, it commands zero, and the Phidgets ramp down at `acceleration`.
- **Nothing on the rover reacts to the base station itself disappearing**, apart from that 0.5 s timeout. There is no latched safe state and no rover-side kill.
- **Hardware watchdog (branch `comms-safety-fixes` in tasc_drive_2027):** the Phidget failsafe is armed on each motor (`failsafe_timeout_ms`, 500 ms). If the rover-side driver stops talking to a motor for that long, the controller stops it by itself. The motor then stays **latched off** until TURN ON is pressed. Without that branch, a frozen process leaves the motors at their last speed.

## Scenarios

| # | Scenario | How | Expected (per code) | Result | Stop time / notes |
|---|---|---|---|---|---|
| T1 | Baseline | Rover 1–2 m away, idle, 60 s | Monitor `OK`; note signal dBm and RTT | | |
| T2 | Range walk-out | Drive or carry the rover slowly away until control is lost, then walk back | Monitor goes WEAK → CRITICAL **before** control is lost. Record where each level started and the **lead time** before the rover stopped responding | | |
| T3 | Hard Wi-Fi cut while driving | Hold stick forward + deadman, then on base `nmcli radio wifi off` (or pull the dongle) | Wheels stop ≤ 0.5 s + ramp-down. Monitor LOST | | |
| T4 | Link restored, stick still held | After T3, `nmcli radio wifi on` while still holding forward | Rover resumes driving on its own. **Watch for a lurch** from queued stale commands | | |
| T5 | Degraded link | On base `sudo tc qdisc add dev <wifi_if> root netem loss 30% delay 150ms`; drive; then try 60% loss. Remove with `sudo tc qdisc del dev <wifi_if> root` | Stuttering / stop-start motion. Monitor WEAK/CRITICAL | | |
| T6 | Base teleop crash | While driving: `pkill -f ps4_teleop` | Stop ≤ 0.5 s | | |
| T7 | Controller unplugged / dead | While driving, unplug the PS4/F310 USB or Bluetooth | ? (depends on whether `joy_node` keeps publishing its last state). **Record this carefully** | | |
| T8 | Kill while link is down | Cut Wi-Fi, press the kill button, restore Wi-Fi | Kill never reaches the rover. Check that the relays did *not* change | | |
| T9 | Rover controller **frozen** | Wheels spinning slowly: `kill -STOP $(pgrep -f ros2_control_node)`; after 3 s `kill -CONT ...` | With the fix: wheels stop ≤ 0.5 s; after CONT the log shows "Failsafe tripped" and motors stay off until TURN ON. Without it: wheels keep spinning. Be ready on the E-stop | | |
| T10 | Rover controller crash | Wheels spinning slowly: `kill -9 $(pgrep -f ros2_control_node)` | Probably stops (handles close), but this has not been verified | | |
| T11 | Dashboard TURN ON ALL after a kill | Kill, then press TURN ON ALL in the GUI | Relays release, all 6 motors reconnect. Repeat presses log "already connected" instead of tearing the motors down | | |
| T12 | Dashboard SOFTWARE KILL | Press kill in the GUI while driving | Motors stop and **stay** off. Mode badge shows SAFE. Log shows no "Reconnecting all motors" | | |
| T13 | Kill during reconnect | Unplug one motor, press TURN ON (it starts retrying), then press kill within 5 s | Kill takes effect immediately; log shows "Motor connection ABORTED" | | |
| T14 | Single-wheel relay toggle | Toggle one wheel in the GUI off, then on | Only that wheel disables, then reconnects; the other 5 keep running | | |
| T15 | Failsafe armed | Look at the rover log right after the first drive command | `failsafe ARMED (500 ms)` for each motor, and **no** "could not enable Phidget failsafe" errors | | |

## Results log

| Date | Tester | Test # | Pass/Fail | CSV file | Notes |
|---|---|---|---|---|---|
| | | | | | |
