"""What the handheld's `state` message carries, kept up to date from the stack's topics."""

from __future__ import annotations

import json
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from pashupati_utils.core.numbers import finite
from pashupati_utils.utils import status
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from dharma_interfaces.msg import (
    ControlStatus,
    DockingStatus,
    HealthStatus,
    LocalizationStatus,
    MappingStatus,
    NavigationStatus,
    SiteStatus,
    TripStatus,
    WaypointPath,
)
from dharma_utils.ros import COMMAND, LATCHED
from pashupati_bridge.core import commands, protocol
from pashupati_bridge.core.summaries import (
    DOCKING_WORDS,
    docking_summary,
    handheld_health,
    inspection_summary,
    mapping_summary,
    mission_text,
    people_summary,
    trip_summary,
)
from pashupati_bridge.utils.polled import Polled, take

DETECTOR_STALE_SEC = 6.0  # anomaly_detector/status and people_status come every 2 s
ROUTE_POINTS = 600  # the route sent to the handheld, at most
DOCKING_NAMES = {getattr(DockingStatus, name): name for name in DOCKING_WORDS}


def level_of(diagnostic) -> int:
    """Return a DiagnosticStatus level as int (rclpy gives the byte field as bytes)."""
    level = diagnostic.level
    return level[0] if isinstance(level, bytes) else int(level)


class Telemetry:
    """Subscribes to the status topics and keeps the handheld's view of the robot."""

    def __init__(self, node, config, on_route):
        self.on_route = on_route  # called with the new route points
        self.state = {
            'mode': 'auto',
            'nav': 'NAV_INACTIVE',
            'nav_msg': '',
            'mission': '',
            'localization': 'none',
            'recording': False,
            'battery': None,
            'driver': None,
            'cmd': [0.0, 0.0, 0.0],
            'health': None,
            'estop': False,
            'field': None,
            'trip': None,
            'docking': None,  # {state, message, charging} once docking status was heard
            'site': '',  # the active site
            'mapping': None,  # {site, scans, rejected, area} while mapping
        }
        self.route: list = []
        self.findings: list = []
        self.detectors = {'inspection': (None, 0.0), 'people': (None, 0.0)}
        sub = node.create_subscription
        polled = Polled()  # latest-value topics at ~20 Hz, taken by current() when read
        docking_status = commands.docking_service('docking/status', config.docking_ns)
        self.polled = [
            sub(NavigationStatus, 'navigation/status', self.on_nav, 10, callback_group=polled),
            sub(DockingStatus, docking_status, self.on_docking, LATCHED, callback_group=polled),
            sub(Twist, 'cmd_vel', self.on_cmd_vel, COMMAND, callback_group=polled),
        ]
        sub(ControlStatus, 'control/status', self.on_control, LATCHED)
        sub(LocalizationStatus, 'localization/status', self.on_localization, LATCHED)
        sub(HealthStatus, 'health/status', self.on_health, LATCHED)
        sub(DiagnosticArray, config.health_diagnostics_topic, self.on_findings, 10)
        sub(
            String, 'anomaly_detector/status', lambda m: self.on_detector('inspection', m), LATCHED
        )
        sub(String, 'perception/people_status', lambda m: self.on_detector('people', m), LATCHED)
        sub(WaypointPath, 'navigation/waypoints', self.on_waypoints, LATCHED)
        sub(TripStatus, 'odometry/trip', self.on_trip, LATCHED)
        sub(SiteStatus, 'site/status', self.on_site, LATCHED)
        sub(MappingStatus, 'mapping/status', self.on_mapping, LATCHED)
        sub(BatteryState, 'battery', self.on_battery, 10)
        sub(DiagnosticArray, config.driver_diagnostics_topic, self.on_driver, 10)

    def current(self) -> dict:
        """Return the state after the navigation, docking and cmd_vel messages received."""
        for sub in self.polled:
            take(sub)
        return self.state

    def on_control(self, msg: ControlStatus):
        """Mode, e-stop and protective field of the control mux."""
        self.state.update(
            mode=status.mode_name(msg), estop=bool(msg.estop), field=status.field_name(msg)
        )

    def on_site(self, msg: SiteStatus):
        """The active site."""
        self.state['site'] = msg.site

    def on_mapping(self, msg: MappingStatus):
        """A mapping session while it runs, None otherwise (the handheld's mapping bar)."""
        self.state['mapping'] = (
            mapping_summary(msg.site, msg.scans, msg.rejected, msg.known_area_m2)
            if msg.active
            else None
        )

    def on_nav(self, msg: NavigationStatus):
        """Keep the follower's state, message and a line about the route."""
        name = status.nav_state_name(msg)
        reasons = list(msg.pause_reasons)
        self.state.update(
            nav=name,
            nav_msg=msg.message,
            mission=mission_text(name, reasons, int(msg.index), int(msg.count)),
        )

    def on_localization(self, msg: LocalizationStatus):
        """'none' or the source of the last correction."""
        self.state['localization'] = status.localization_text(msg)

    def on_findings(self, msg: DiagnosticArray):
        """Keep the health monitor's findings (the computer's figures)."""
        self.findings = status.findings(msg)

    def on_health(self, msg: HealthStatus):
        """ok, issues and the computer's load."""
        self.state['health'] = handheld_health(status.health_summary(msg, self.findings))

    def on_detector(self, key: str, msg: String):
        """Keep the status JSON of the anomaly or person detector."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.detectors[key] = (data, time.monotonic())

    def detector(self, key: str, summarize):
        """Return the summary of a detector, None when none ever ran."""
        data, seen = self.detectors[key]
        if data is None:
            return None
        return summarize(data, time.monotonic() - seen > DETECTOR_STALE_SEC, time.time())

    def inspection(self):
        """Return the inspection part of the state, None without a detector."""
        return self.detector('inspection', inspection_summary)

    def people(self):
        """Return the people part of the state, None without a detector."""
        return self.detector('people', people_summary)

    def inspection_list(self, name: str):
        """Return (ok, message, data) for inspection_models / inspection_categories."""
        data, seen = self.detectors['inspection']
        if data is None or time.monotonic() - seen > DETECTOR_STALE_SEC:
            return False, 'inspection not running (INSPECTION=true in pashupati.env)', None
        listed = data.get(name.split('_')[1])
        if not isinstance(listed, list):
            return False, 'update the robot: its inspection has no own types yet', None
        return True, '', [m for m in listed if isinstance(m, dict)][:30]

    def on_waypoints(self, msg: WaypointPath):
        """Keep the loaded route and push it to the handheld."""
        points = [[round(w.x, 2), round(w.y, 2), round(w.dwell_sec, 1)] for w in msg.waypoints]
        self.route = protocol.simplify_route(points, ROUTE_POINTS)
        self.on_route()

    def on_trip(self, msg: TripStatus):
        """Distance and speeds since the last trip_reset (dharma_odometry)."""
        since = msg.since.sec + msg.since.nanosec * 1e-9
        self.state['trip'] = trip_summary(
            msg.distance, msg.moving_sec, msg.speed, msg.average, msg.max_speed, since
        )

    def on_docking(self, msg: DockingStatus):
        """The docking state in the app's words."""
        name = DOCKING_NAMES.get(int(msg.state), '')
        self.state['docking'] = docking_summary(name, msg.message, msg.charging)

    def on_battery(self, msg: BatteryState):
        """Battery readings."""
        self.state['battery'] = {
            'pct': finite(msg.percentage * 100.0, 0),
            'v': finite(msg.voltage, 1),
            'a': finite(msg.current, 1),
            'temp': finite(msg.temperature, 0),
        }

    def on_driver(self, msg: DiagnosticArray):
        """Keep the robot driver's status line."""
        if msg.status:
            first = msg.status[0]
            self.state['driver'] = {'level': level_of(first), 'msg': first.message}

    def on_cmd_vel(self, msg: Twist):
        """Keep the command the control mux sends to the robot."""
        self.state['cmd'] = [round(msg.linear.x, 2), round(msg.linear.y, 2),
                             round(msg.angular.z, 2)]  # fmt: skip
