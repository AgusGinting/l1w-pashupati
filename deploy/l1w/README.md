# Genisom L1W deployment

The configuration of the ZSBot Genisom L1W (Jetson Orin NX at `192.168.234.234`, motion computer at
`192.168.234.1`, Livox Mid-360S at `192.168.123.20`). These two files are the robot's
`/etc/pashupati/pashupati.env` and `/etc/pashupati/site.yaml`, with the secrets left out.

The robot package is the submodule `src/xtras/robots/genisom_l1w_ros2`
([l1w_ros2](https://github.com/DarmawanRobotics/l1w_ros2)). It is pinned to a commit that adds a
`Mid360s` section to `l1w_bringup/config/MID360_config.json`, because this L1W carries a
Mid-360S ([l1w_ros2#14](https://github.com/DarmawanRobotics/l1w_ros2/pull/14)).

## Install

```bash
git clone --recurse-submodules https://github.com/AgusGinting/l1w-pashupati.git ~/dev/Pashupati
cd ~/dev/Pashupati
sudo install -D -m 640 -o root -g "$(id -gn)" deploy/l1w/pashupati.env /etc/pashupati/pashupati.env
sudo install -D -m 640 -o root -g "$(id -gn)" deploy/l1w/site.yaml /etc/pashupati/site.yaml
sudo install -D -m 644 deploy/l1w/fastdds.xml /etc/pashupati/fastdds.xml
sudoedit /etc/pashupati/pashupati.env   # CAMERA_URL user and password, CC_TOKEN
sudoedit /etc/pashupati/site.yaml       # teleop_udp_node token, the same as in the handheld
scripts/setup.sh install                # Dharma, SDKs, apt, build
scripts/setup.sh install service
sudo systemctl start pashupati
```

## Secrets to fill in

| File | Key | Value |
|---|---|---|
| `pashupati.env` | `CAMERA_URL` | the read user and password of the motion computer's MediaMTX (`/opt/app_launch/mediamtx.yml` there) |
| `pashupati.env` | `CC_TOKEN` | the robot's NETRA token |
| `site.yaml` | `teleop_udp_node.token` | the handheld's token |

## Robot specifics

- The camera stream on the motion computer asks for a login on every protocol (RTSP, WebRTC, HLS).
- `rtsp_camera.max_fps: 20` gives about 15 fps: the node drops frames that arrive early.
- `fastdds.xml` (`IMAGE_DDS_PROFILE`) gives Fast DDS a 32 MB shared-memory segment.
  With the default 512 KB a 1280x720 image (2.7 MB) is overwritten before the readers have it:
  `/front_camera/image_raw` arrived at 0-1 Hz of 5 and the tag detector got no image at all.
  Only the publishers get it (rtsp_camera, apriltag_throttle): readers without it get every
  frame, and each process that loads it allocates the 32 MB at start.
- `video_stream_node.max_width: 640`: the handheld's WebRTC video at 640x360, 800 kbps.
- `PEOPLE` and `INSPECTION` are off until `scripts/setup.sh install people_model ollama`.
- The user `robot` needs numpy 1.x (`pip3 install --user numpy==1.21.6`): the system's numpy 2.2.6
  in `/usr/local` breaks the apt OpenCV.
- `ROBOT_PRESTART` stops the vendor's `driver-livox` and `forward`: Pashupati runs its own Livox
  driver.
- No RealSense is fitted: `l1w_arc_dock/l1w.launch.py` starts `l1w_bringup` with `use_camera:=false`,
  `lidar_sector_node.depth` is off and the health monitor watches the RTSP camera instead.
- AprilTag 0 (the dock) is not detected by Pashupati: the vendor's ARC reads it itself, and its stale
  TF here made the health monitor halve every command, the handheld's stick too.
- `CC_URL` is empty (no NETRA uplink) until the command center is reachable.

## Docking and charging

The vendor's ARC (`arc_state_machine`, `charging_alignment_server` under `robot_alg_manager`) docks
the robot, and `arc_platform` on the motion computer charges it. Pashupati only commands it:

- `ROBOT_DRIVER=l1w_arc_dock/l1w.launch.py` starts `l1w_bringup` with `arc_dock_node`
  ([l1w_arc_dock](../../src/xtras/robots/l1w_arc_dock)) in the driver namespace, so the docking
  services are `/l1w/docking/dock|undock|stop` and the status `/l1w/docking/status`.
- `docking_ns: l1w/docking` points the handheld (`dock_start`, `dock_stop`, `state.docking`) and
  NETRA there. Dharma's own `docking_node` (`/docking/*`) still runs and nothing calls it.
- `arc_bridge` talks to the vendor's `/arc/*` topics (zenoh, domain 24) and serves
  `arc_dock_node` on UDP `127.0.0.1:47220`. It runs from its own unit, so restarting Pashupati
  never cuts a dock or a charge:

  ```bash
  sudo cp install/l1w_arc_dock/share/l1w_arc_dock/systemd/l1w-arc-bridge.service /etc/systemd/system/
  sudo systemctl daemon-reload && sudo systemctl enable --now l1w-arc-bridge
  echo -n '{"cmd":"status","seq":1}' | nc -u -w1 127.0.0.1 47220
  ```

- While docking holds the robot (going, aligning, program, docked, undocking) the handheld's stick
  is zero and `nav_start`, `nav_resume` and `stand_up` are refused: undock first.
- `l1w_driver` does not take the control right from roamer (the vendor's docking mode).
