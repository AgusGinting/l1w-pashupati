#!/usr/bin/env python3
"""arc_dock_node: Pashupati's docking/* for the L1W, backed by the vendor ARC.

Replaces dharma docking_node on the L1W. The vendor ARC (Jetson) aligns and
walks onto the dock, arc_platform (Firefly) switches the dock current on.
This node only sequences them:

  dock:   /l1w/roamerx_control_right -> wait function_mode=roamer -> bridge dock
  undock: (abort a running dock) -> bridge undock -> wait done
          -> /l1w/control_right -> wait function_mode=sdk -> IDLE

ARC is reached through arc_bridge (UDP JSON on localhost) because it lives on
another RMW and domain. Publishes docking/status (DockingStatus, latched) and
/l1w/charge_state, so the handheld, NETRA and the mux see one docking state.
"""
import json
import math
import socket
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from dharma_interfaces.msg import ControlStatus, DockingStatus

S = DockingStatus
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

ARC_TO_DOCKING = {4: S.CENTERING, 5: S.APPROACHING, 6: S.SITTING,
                  8: S.UNDOCKING, 9: S.UNDOCKING}
OFFLINE_FAIL_S = 2.0


def docking_state(phase, arc_id, charging, resuming, op=None):
    """DockingStatus.state for a bridge status. Pure, so it is unit tested."""
    if resuming or phase == 'failing':  # handing control back / ARC backing off after a failure
        return S.UNDOCKING
    if phase == 'starting':             # ARC accepted START, still in its STANDBY delay
        return S.UNDOCKING if op == 'undock' else S.SEARCHING
    if phase == 'failed':
        return S.FAILED
    if phase in ('idle', 'done'):
        return S.IDLE
    if phase == 'charging' or arc_id == 7:
        return S.DOCKED if charging else S.CHARGING
    if phase == 'undocking':
        return S.UNDOCKING
    if phase == 'docking':
        # ARC waits ~3 s in STANDBY before COARSE: the tag is being looked for.
        return ARC_TO_DOCKING.get(arc_id, S.SEARCHING)
    return S.IDLE


def charging_status(dock_on, battery_seen, since_current, since_dock_on, hold, grace,
                    temp=None, hot=45.0):
    """(charging, message) while sitting on the dock. Pure, so it is unit tested.

    dock_on: the dock reports CHARGING (pins energised). That alone is not charging: a
    battery whose BMS keeps its charge MOS off draws nothing, so the battery current is
    the truth; with no battery topic at all, fall back to the dock.
    """
    if not dock_on:
        return False, 'di dock'
    if not battery_seen:
        return True, 'di dock, mengisi'
    if since_current is not None and since_current < hold:
        return True, 'di dock, mengisi'
    if since_dock_on is not None and since_dock_on < grace:
        return False, 'di dock, menunggu arus pengisian'
    if temp is not None and temp == temp and temp >= hot:   # temp == temp: not NaN
        # Seen on the L1W: the BMS keeps its charge MOS off above ~45 C (46 C every time).
        return False, f'di dock, baterai panas {temp:.0f} °C: BMS menahan pengisian, menunggu dingin'
    return False, 'di dock, dock ON tapi baterai tidak menerima arus'


def charge_state(state):
    """/l1w/charge_state value (driver contract: idle|docking|charging|undocking|error)."""
    if state == S.FAILED:
        return 'error'
    if state in (S.CHARGING, S.DOCKED):
        return 'charging'
    if state == S.UNDOCKING:
        return 'undocking'
    if state == S.IDLE:
        return 'idle'
    return 'docking'


class BridgeClient:
    """UDP JSON client for arc_bridge; one socket per call keeps threads apart."""

    def __init__(self, host, port):
        self.addr = (host, port)
        self.seq = 0
        self.lock = threading.Lock()

    def call(self, cmd, timeout):
        with self.lock:
            self.seq += 1
            seq = self.seq
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(timeout)
        try:
            s.sendto(json.dumps({'cmd': cmd, 'seq': seq}).encode(), self.addr)
            while True:
                rep = json.loads(s.recvfrom(4096)[0])
                if rep.get('seq') == seq:
                    return rep
        except (OSError, ValueError) as e:
            return {'ok': False, 'reason': f'BRIDGE_UNREACHABLE {e}', 'online': False}
        finally:
            s.close()


class ArcDockNode(Node):
    def __init__(self):
        super().__init__('arc_dock_node')
        p = self.declare_parameter
        self.bridge = BridgeClient(p('bridge_host', '127.0.0.1').value,
                                   p('bridge_port', 47220).value)
        robot_ns = '/' + p('robot_ns', 'l1w').value.strip('/')
        self.mode_timeout = p('control_timeout', 8.0).value
        self.abort_timeout = p('abort_timeout', 15.0).value
        self.handback_timeout = p('handback_timeout', 10.0).value
        self.handback_failed = False  # last run ended but the SDK never got control back
        self.charge_min_a = p('charge_current_min', 0.1).value
        self.charge_hold = p('charge_hold', 5.0).value
        self.charge_grace = p('charge_grace', 15.0).value
        self.battery_seen = False
        self.battery_temp = None
        self.battery_hot = p('battery_hot_temp', 45.0).value
        self.last_current_t = None     # last battery sample above charge_current_min
        self.dock_on_t = None          # when the dock started reporting CHARGING
        self.control_seen = False      # first /control/status is a baseline, not an edge

        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.status = {}             # last bridge status
        self.function_mode = ''      # from the driver diagnostics
        self.estop = False
        self.op = None               # 'dock' | 'undock' | None
        self.resuming = False        # control_right in progress after an undock
        self.message = ''
        self.mode_event = threading.Condition(self.lock)

        self.roamer_cli = self.create_client(
            Trigger, f'{robot_ns}/roamerx_control_right', callback_group=cb)
        self.sdk_cli = self.create_client(
            Trigger, f'{robot_ns}/control_right', callback_group=cb)
        self.create_subscription(DiagnosticArray, f'{robot_ns}/diagnostics',
                                 self.on_diag, 10, callback_group=cb)
        self.create_subscription(ControlStatus, '/control/status', self.on_control,
                                 LATCHED, callback_group=cb)
        # Best effort matches both a reliable and a best-effort battery publisher.
        self.create_subscription(
            BatteryState, f'{robot_ns}/battery', self.on_battery,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT), callback_group=cb)
        self.status_pub = self.create_publisher(DockingStatus, 'docking/status', LATCHED)
        self.charge_pub = self.create_publisher(
            String, p('charge_state_topic', f'{robot_ns}/charge_state').value, LATCHED)
        self.create_service(Trigger, 'docking/dock', self.srv_dock, callback_group=cb)
        self.create_service(Trigger, 'docking/undock', self.srv_undock, callback_group=cb)
        # Internal only (e-stop path, tools); never advertised to the handheld.
        self.create_service(Trigger, 'docking/stop', self.srv_stop, callback_group=cb)
        self.last_pub = None
        self.offline_since, self.last_phase = None, 'idle'
        self.create_timer(0.2, self.tick, callback_group=cb)

    # ---------------------------------------------------------------- inputs
    def on_diag(self, msg):
        for st in msg.status:
            for kv in st.values:
                if kv.key == 'function_mode':
                    with self.lock:
                        self.function_mode = kv.value
                        self.mode_event.notify_all()
                    return

    def on_battery(self, msg):
        self.battery_seen = True
        self.battery_temp = msg.temperature
        if msg.current > self.charge_min_a:
            self.last_current_t = time.monotonic()

    def on_control(self, msg):
        if not self.control_seen:
            # Latched state at (re)start: an e-stop already engaged is not a new press, and
            # acting on it would stop ARC under a robot that is sitting on the dock charging.
            self.control_seen, self.estop = True, msg.estop
            return
        rising = msg.estop and not self.estop
        self.estop = msg.estop
        arc_busy = self.status.get('arc_state_id') not in (0, None)
        if rising and (self.op or arc_busy or self.function_mode == 'roamer'):
            # Stop ARC, then back to l1w_driver, so the mux's e-stop (zero command) is
            # what the robot obeys.
            self.start_abort('dihentikan e-stop')

    # ---------------------------------------------------------------- helpers
    def trigger(self, cli, timeout=3.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return False, f'{cli.srv_name} tidak tersedia'
        fut = cli.call_async(Trigger.Request())
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return False, f'{cli.srv_name} timeout'
        res = fut.result()
        return res.success, res.message

    def wait_mode(self, mode, timeout):
        with self.lock:
            return self.mode_event.wait_for(lambda: self.function_mode == mode, timeout)

    def take_roamer(self):
        if self.function_mode == 'roamer':
            return True, ''
        ok, msg = self.trigger(self.roamer_cli)
        if not ok:
            return False, f'roamer control ditolak: {msg}'
        if not self.wait_mode('roamer', self.mode_timeout):
            return False, f'function_mode tetap {self.function_mode or "?"}, bukan roamer'
        return True, ''

    def wait_arc(self, ids, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.bridge.call('status', 1.0).get('arc_state_id') in ids:
                return True
            time.sleep(0.3)
        return False

    def stop_arc(self, timeout):
        """STOP until ARC is in STANDBY: one STOP is not always honoured mid-run, and after
        a failure ARC can cycle CHARGED_EXIT <-> FAILURE_CONTACT on its own."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.bridge.call('stop', 1.0)
            if self.wait_arc({0}, 2.0):
                return True
        return False

    def start_handback(self, final_message, stop_first=False):
        """Run (stop ARC and) resume_sdk in the background; one at a time."""
        with self.lock:
            if self.resuming:
                return False
            self.op, self.resuming = None, True

        def run():
            text = final_message
            if stop_first and not self.stop_arc(self.abort_timeout):
                text = f'{final_message}; ARC belum kembali STANDBY'
            self.resume_sdk(text)
        threading.Thread(target=run, daemon=True).start()
        return True

    def start_abort(self, final_message):
        return self.start_handback(final_message, stop_first=True)

    # -------------------------------------------------------------- services
    def srv_dock(self, req, res):
        res.success, res.message = self.dock()
        return res

    def dock(self):
        if self.estop:
            return False, 'e-stop aktif'
        st = self.bridge.call('status', 1.0)
        if not st.get('online'):
            return False, f'ARC tidak terhubung ({st.get("reason") or "arc_state stale"})'
        if self.op or self.resuming or st.get('phase') in ('docking', 'undocking', 'charging'):
            return False, f'sedang {self.op or st.get("phase")}'
        if st.get('arc_state_id') != 0:
            # Check before taking roamer: a refused dock must not leave the robot in roamer.
            return False, f'ARC belum STANDBY ({st.get("arc_state")}), coba lagi sebentar'
        ok, msg = self.take_roamer()
        if not ok:
            return False, msg
        rep = self.bridge.call('dock', 10.0)
        if not rep.get('ok'):
            self.start_handback(f'dock ditolak ARC: {rep.get("reason")}')
            return False, f'ARC menolak dock: {rep.get("reason")}'
        with self.lock:
            self.op, self.message, self.handback_failed = 'dock', 'docking dimulai', False
        return True, 'docking dimulai'

    def srv_undock(self, req, res):
        res.success, res.message = self.undock()
        return res

    def undock(self):
        if self.estop:
            return False, 'e-stop aktif'
        st = self.bridge.call('status', 1.0)
        if not st.get('online'):
            return False, 'ARC tidak terhubung'
        if st.get('phase') == 'undocking' or self.op == 'undock' or self.resuming:
            return True, 'undock sudah berjalan'
        if st.get('arc_state_id') not in (0, 7):
            # Abort the approach (or a failure cycle) first: ARC only accepts CHARGED_EXIT
            # from STANDBY or CHARGING.
            if not self.stop_arc(self.abort_timeout):
                return False, 'ARC belum kembali STANDBY setelah dihentikan'
        ok, msg = self.take_roamer()
        if not ok:
            return False, msg
        rep = self.bridge.call('undock', 10.0)
        if not rep.get('ok'):
            self.start_handback(f'undock ditolak ARC: {rep.get("reason")}')
            return False, f'ARC menolak undock: {rep.get("reason")}'
        with self.lock:
            self.op, self.message, self.handback_failed = 'undock', 'undock dimulai', False
        return True, 'undock dimulai'

    def srv_stop(self, req, res):
        started = self.start_abort('dihentikan')
        res.success = True
        res.message = ('menghentikan ARC, lalu kendali kembali ke SDK' if started
                       else 'penghentian sudah berjalan')
        return res

    def resume_sdk(self, final_message):
        """Give the robot back to l1w_driver; IDLE only once function_mode=sdk is seen.

        dog_task can ignore a control_right sent while ARC still holds roamer, so it is
        retried every second until the driver reports sdk or handback_timeout runs out.
        """
        end = time.monotonic() + self.handback_timeout
        msg = ''
        while self.function_mode != 'sdk' and time.monotonic() < end:
            _, msg = self.trigger(self.sdk_cli, timeout=2.0)
            self.wait_mode('sdk', 1.0)
        ok = self.function_mode == 'sdk'
        with self.lock:
            self.resuming, self.handback_failed = False, not ok
            self.message = final_message if ok else (
                f'{final_message}; kendali SDK tidak kembali dalam '
                f'{self.handback_timeout:.0f} dtk (function_mode={self.function_mode or "?"}, {msg})')

    # ------------------------------------------------------------------ loop
    def tick(self):
        st = self.bridge.call('status', 0.3)
        now = time.monotonic()
        if st.get('online'):
            self.offline_since = None
            phase = st.get('phase', 'idle')
        else:
            self.offline_since = self.offline_since or now
            # One lost poll must not abort a run; 2 s without ARC does.
            phase = 'failed' if now - self.offline_since > OFFLINE_FAIL_S else self.last_phase
            st.setdefault('error', 'ARC tidak terhubung')
        self.last_phase = phase
        dock_on = bool(st.get('charging'))   # dock_state CHARGING: pins energised
        if not dock_on:
            self.dock_on_t = None
        elif self.dock_on_t is None:
            self.dock_on_t = now
        charging, charge_msg = charging_status(
            dock_on, self.battery_seen,
            now - self.last_current_t if self.last_current_t else None,
            now - self.dock_on_t if self.dock_on_t else None,
            self.charge_hold, self.charge_grace, self.battery_temp, self.battery_hot)
        with self.lock:
            self.status = st
            op = self.op
            end_run = op and phase in ('done', 'failed') and not self.resuming
            if end_run:
                final = ('undock selesai' if phase == 'done'
                         else f'gagal: {st.get("error") or st.get("reason") or phase}')
            # op stays 'dock' while CHARGING: ARC can still leave CHARGING on its own
            # (T19 charging fault -> back off the dock), and that end must hand control back.
            if phase == 'charging' and not self.resuming:
                self.message = charge_msg
        if end_run:
            # The run ended: hand control back before reporting IDLE/FAILED.
            self.start_handback(final)
        with self.lock:
            resuming, message = self.resuming, self.message
        if not st.get('online') and not op and not resuming:
            phase = 'idle'          # ARC down while nothing runs is not a docking failure
            message = 'ARC tidak terhubung'
        state = docking_state(phase, st.get('arc_state_id'), charging, resuming, st.get('op'))
        if self.handback_failed and not resuming and state == S.IDLE:
            state = S.FAILED        # ARC is done but the robot is still not back in SDK control
        self.publish(state, charging, message)

    def publish(self, state, charging, message):
        key = (state, charging, message)
        if key == self.last_pub:
            return                  # latched topic: publish on change only
        self.last_pub = key
        m = DockingStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state, m.charging, m.message, m.attempt = state, charging, message, 1
        m.tag_age = math.inf        # tag geometry stays inside ARC
        self.status_pub.publish(m)
        self.charge_pub.publish(String(data=charge_state(state)))


def main():
    rclpy.init()
    node = ArcDockNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
