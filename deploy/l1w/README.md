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
- `video_stream_node.max_width: 640`: the handheld's WebRTC video at 640x360, 800 kbps.
- `PEOPLE` and `INSPECTION` are off until `scripts/setup.sh install people_model ollama`.
- The user `robot` needs numpy 1.x (`pip3 install --user numpy==1.21.6`): the system's numpy 2.2.6
  in `/usr/local` breaks the apt OpenCV.
- `ROBOT_PRESTART` stops the vendor's `driver-livox` and `forward`. The vendor's ARC docking needs
  them: stop Pashupati (`sudo systemctl stop pashupati`) while it runs.
