# l1w_arc_dock

Docking and charging for the Genisom L1W, using the vendor ARC that ships on the robot.
Pashupati calls the same `docking/*` services as on other robots; this package replaces
`docking_node` on the L1W.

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
