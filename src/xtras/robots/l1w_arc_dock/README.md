# l1w_arc_dock

Docking and charging for the Genisom L1W. Two modes, switched with
`sudo scripts/dock_mode.sh arc|sdk|status` (robot idle, not docked):

- **sdk** (preferred): Pashupati's dharma `docking_node` drives the robot in SDK control, as
  on other robots. This package only supplies what it needs on the L1W: the dock tag as a TF
  frame (the vendor AprilTag pose, already calibrated to the dock) and the charge hooks
  (`arc_platform` powers the dock). The robot never leaves SDK control, so there is no
  roamer handover, and the mux's e-stop, protective field and arming stay in force.
- **arc**: the vendor ARC state machine aligns and walks onto the dock in roamer control;
  `arc_dock_node` serves `docking/*` for it. Kept as the fallback; described further below.

## SDK mode

```
dharma docking_node (/docking/*) --control/nav_cmd_vel--> control_mux --> /l1w/cmd_vel (SDK)
   | tag TF 'charging_dock'                    hooks: sit /l1w/sit_down, stand /l1w/stand_up
   |                                                  charge /l1w/dock_power/on, stop_charge .../off
dock_support_node --UDP 127.0.0.1:47220--> arc_bridge --mode sdk (vendor zenoh, domain 24)
                                              |-> /arc/perception_mode_cmd -> apriltag_localization
                                              |<- /arc/perception_dock_pose
                                              |-> /arc/arc_state 6, 7, 8   -> arc_platform (dock)
```

- `arc_state_machine` and `charging_alignment_server` are off (`dock_mode.sh sdk`), so
  `arc_bridge` is the only publisher of `/arc/arc_state`; it refuses to power the dock if it
  sees another one.
- The tag TF is anchored on the camera: `front_camera_optical_frame -> arc_dockbase` is
  `inv(T_vbase_cam) * T_vbase_dockbase`, so the vendor's own baselink origin (which differs
  from Pashupati's base_link) cancels out. `arc_dockbase -> charging_dock` is the inverse of the
  dock calibration `T_tag_dockbase`.
- `config/l1w_docking_sdk.yaml` holds the proposed `docking_node` and `dock_support_node`
  parameters; the goal pose comes from the dock calibration (ARC's pre-sit pose).
- Charge hooks: `dock_power/on` publishes `arc_state` 6 (arc_platform checks the electrodes,
  dock CONTACT) then 7 (arc_platform sends CHARGING over BLE, dock CHARGING);
  `dock_power/off` publishes 8 (dock FINISHED, power off) then 0. `docking_node` confirms
  charging from `/l1w/battery` (`power_supply_status`), so a battery whose BMS refuses current
  (seen when it is hot, about 46 C) is reported, not hidden.

## ARC mode

```
handheld / NETRA -> /docking/dock, /docking/undock (Trigger, Pashupati domain 0)
  arc_dock_node --UDP JSON 127.0.0.1:47220--> arc_bridge (vendor zenoh, domain 24)
     |                                          |-> /arc/start_arc  -> arc_state_machine (Jetson)
     |-> /l1w/roamerx_control_right, /l1w/control_right            -> charging_alignment_server
     <- /l1w/diagnostics (function_mode)        <- /arc/arc_state, /arc/dock_state
                                                arc_platform (Firefly) powers the dock in CHARGING
```

One owner per resource: dog_task UDP 8081 is only `l1w_driver`, `/arc/*` only `arc_bridge`,
the dock serial port only `arc_platform`. `l1w_pile_bridge` and `dog_lying_down` are not used.

## Sequence

- **dock**: `roamerx_control_right`, wait `function_mode=roamer`, ARC COARSE -> FINE ->
  CONTACT -> CHARGING. arc_platform confirms the contact and switches the dock on.
- **undock**: (abort a running dock first) ARC CHARGED_EXIT -> UNDOCK_RESET (backs ~1 m),
  then `control_right`, wait `function_mode=sdk`, then IDLE.
- **failure**: ARC backs off the dock by itself; control goes back to `l1w_driver` only once
  ARC is in STANDBY again (state UNDOCKING meanwhile, FAILED after).
- **e-stop** (`/control/status` estop rising): ARC stopped, control back to `l1w_driver`.

The robot must be standing about 0.7-1.0 m in front of the dock, facing the tag (ARC COARSE
accepts y +-0.8 m, yaw +-30 deg).

## docking/status (DockingStatus, latched)

| ARC | state |
|---|---|
| STANDBY right after dock (3 s start delay) | SEARCHING |
| DOCK_ALIGN_COARSE / FINE / DOCK_CONTACT | CENTERING / APPROACHING / SITTING |
| CHARGING, dock not powered yet / powered | CHARGING / DOCKED (`charging=true`) |
| CHARGED_EXIT, UNDOCK_RESET, failure back-off, control handover | UNDOCKING |
| run failed | FAILED (`message` = ARC error) |

`/l1w/charge_state` (String, latched) follows it: idle | docking | charging | undocking | error.

`charging` (and DOCKED vs CHARGING) comes from the battery, not from the dock alone: the dock can
report CHARGING with its pins energised while the battery's BMS keeps its charge MOS off and
draws nothing. `charging=true` only while `/l1w/battery` current > `charge_current_min` (0.1 A,
held `charge_hold` 5 s). Messages: "di dock, mengisi" | "di dock, menunggu arus pengisian"
(first `charge_grace` 15 s) | "di dock, dock ON tapi baterai tidak menerima arus". Without a
battery topic the dock state is used.

The first `/control/status` after (re)start is only a baseline: an e-stop already latched then
does not stop ARC under a robot that is sitting on the dock.

## Run

- `arc_bridge`: `systemd/l1w-arc-bridge.service` (own unit, vendor RMW, independent of
  pashupati.service). Test: `echo -n '{"cmd":"status","seq":1}' | nc -u -w1 127.0.0.1 47220`.
- `arc_dock_node`: started by the Pashupati stack instead of `docking_node` on the L1W.
  Parameters: `bridge_host`, `bridge_port`, `robot_ns` (l1w), `control_timeout` (8 s),
  `abort_timeout` (15 s), `handback_timeout` (10 s: `control_right` is retried every second
  until `function_mode=sdk`; otherwise the state is FAILED), `charge_state_topic`.

## Vendor tuning (not in this repo; backups in ~/arc_backup on the Jetson)

- `charging_alignment_params.yaml` (XGW): FINE forward speed 0.15 -> 0.08 m/s.
- `arc_state_machine_params.yaml` (XGW): `contact_start_pose` y_tol 0.025 -> 0.035,
  yaw_tol 0.05 -> 0.07 (stops the FINE stage flip-flopping on tag noise).
- `apriltag_localization_pc_config.yaml`: `T_tag_dockbase_calib` from the dock calibration
  (`StartArc{cmd: 2, secondary_cmd: 2}` with the robot sitting on the dock).
