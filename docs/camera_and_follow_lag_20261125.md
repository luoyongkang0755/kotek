# Camera recovery and follower-lag observations — 2026-11-25

## Camera failure and recovery

The unhealthy service was robot-side `robot-cameras`, not the station camera
viewers (those containers have no Docker healthcheck). Its restart counter
had reached 7163. The stored old container configuration exposed host
`/dev/video0`, now a RealSense depth stream. The USB camera node attempted
2880x1860 `uyvy2rgb` and aborted with unsupported-format errors.

The actual GMSL capture device was `/dev/video6`, also selected by the stable
`/dev/cam_front` alias. The existing robot `compose.override.yaml` already
mapped `/dev/video6` and supplied `CAM_FRONT_DEVICE=/dev/video6`; these settings
were absent from the old running container. Only the `cameras` service was
force-recreated using existing base/override files and images. No motion
service, arm parameter, motor-enable state or e-stop state was changed.

After recreation, the service was running/healthy with restart count zero.
Its log confirmed UYVY 2880x1860 at 10 Hz on `/dev/video6`, and the healthcheck
confirmed compressed image data. A six-second subscription from the station
received 59 compressed images at approximately 10.0005 Hz and 1199 follower
joint messages at approximately 199.957 Hz. `station-armteleop` remained running.

## Separate follower-lag investigation

Actual live controller parameters were 100 Hz command scheduling, 10 Hz
low-pass cutoff, MOVE-J speed 50%, arm target slew limit 1 rad/s, jaw target
slew limit 0.1 m/s, deadman freshness 0.2 s and haptics disabled.
The 1 rad/s limit means a 90-degree change of target takes at least about
1.57 seconds through this limiter, independently of any additional physical
driver response. This is a potential contributor to lag behind a fast leader,
not a measurement of the complete end-to-end delay.

Five station-to-robot wired pings had mean RTT 0.296 ms, maximum 0.573 ms,
zero loss. These ICMP results alone do not establish DDS/control latency.
An 18-second passive command/feedback recording saw 3591 joint messages near
200 Hz with maximum arrival gap about 12.9 ms, but zero commands and zero held
deadman samples. Therefore it cannot quantify follower tracking lag during
motion. Logs also contained a J5 target clamp and repeated engage/re-anchor
events; their contribution to the user's symptom is not yet established.

The camera fault was real and is repaired, but its causation of follower lag
has not been demonstrated. No speed/limit was raised. A supervised small-motion
episode with passive command/feedback capture is still required to distinguish
command shaping from physical tracking delay. Static capture evidence is saved
under `data/teleop_latency_20261125/`.
