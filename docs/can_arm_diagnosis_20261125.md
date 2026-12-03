# Follower CAN silence — 2026-11-25

The user confirmed that follower power and CAN cabling were connected. Station
SSH and robot SSH worked. No motor enable, e-stop reset, joint target or raw CAN
data-frame transmission was requested by this diagnostic session.

## Findings

- Robot `can_arm` is the gs_usb adapter with serial
  `0035002D5246571120393733`, USB path `1-4.1.2:1.0`. This matches the robot's
  udev rule; it is not one of the unused onboard `can0`–`can3` interfaces.
- Configured bitrate is 1,000,000 bit/s, matching `/etc/default/can-can_arm`
  and the robot's configured bring-up. This verifies the host configuration,
  not the connected controller's actual bitrate.
- Six seconds of passive CAN reception observed zero frames, including no
  error frames delivered to the receiving socket. RX/TX packet and error
  counters did not advance on `can_arm` during that window. In contrast,
  `can_base` received 2,563 frames and transmitted 181 frames.
- Initial state was `ERROR-WARNING`, with historical `error_passive=4946`.
  These cumulative values are not evidence of that many new errors in the
  sampling window. Historical RX packets also show the adapter has carried
  traffic in the past; they do not establish current traffic.
- `robot-piper` was running but unhealthy. Its main process remained blocked
  in `/robot/bin/wait-can.sh can_arm`; the actual Piper ROS driver had not
  started. The wait script checks only that RX counters increase.
- The healthcheck requires actual `/joint_states_single` data, so unhealthy
  status is consistent with the blocked startup. This does not establish a
  ROS-domain or ROS-message decoding failure as the primary cause.

## Controlled reset test

The station's `station-armteleop` command service was stopped first. Only
`can-up@can_arm.service` on the robot was restarted, using the installed unit
and its unchanged 1 Mbps bitrate and 1000-entry TX queue. Base CAN was not
reconfigured. The Piper launch remains `auto_enable:=false`.

The adapter returned to `ERROR-ACTIVE` (normal CAN controller state, not proof
of successful communication), but another six-second sample still received
zero frames. The wait script and unhealthy Piper status persisted. Final
checks confirmed `station-armteleop` exited and `can_arm` remained UP at 1 Mbps.
The command service was deliberately not restarted without follower feedback.

## Remaining isolation

An interface-state reset alone did not restore the incoming CAN data path.
Software evidence does not identify which external link component failed.
Check the follower cable against the identified adapter, device communication
power/controller state, connector pinout and H/L continuity, termination and
the actual device bitrate using the lab's hardware procedure. Adapter
transceiver damage is also not ruled out. Do not bypass `wait-can`, enable
motors, or transmit guessed CAN frames merely to make the healthcheck green.

Before/after evidence is saved under `data/can_diagnosis_20261125/`.
