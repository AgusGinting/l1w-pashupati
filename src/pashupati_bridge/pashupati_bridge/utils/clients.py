"""The service clients behind the handheld's commands, and the requests they get."""

from __future__ import annotations

import time

from pashupati_utils.utils.params import set_parameters_request
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.task import Future
from std_srvs.srv import Trigger

from dharma_interfaces.msg import SiteStatus
from dharma_interfaces.srv import LoadPath, LoadSite, MarkStopPoint, SetMode, StartMapping
from dharma_utils.ros import LATCHED
from pashupati_bridge.core import commands
from pashupati_bridge.core.routes import route_path
from pashupati_bridge.utils.polled import WhilePending

CRUISE = 'speed.cruise'  # the follower's patrol speed


class CommandClients:
    """command name -> (client, request factory(args)); the factory raises ValueError on junk."""

    def __init__(self, node, config, speed_range):
        self.node = node
        self.config = config
        self.speed_range = speed_range  # () -> (low, high) m/s of the patrol speed
        self.table: dict = {}
        self.group = WhilePending()  # ~30 clients, all idle but while a command runs
        for name, service in commands.TRIGGERS.items():
            self.add_trigger(name, commands.docking_service(service, config.docking_ns))
        self.table['set_mode'] = (
            self.client(SetMode, 'control/set_mode'),
            lambda a: SetMode.Request(mode=commands.mode_of(a), source=config.remote_source),
        )
        self.table['mark_stop'] = (
            self.client(MarkStopPoint, 'route/mark_stop_point'),
            lambda a: MarkStopPoint.Request(
                dwell_sec=commands.dwell_seconds(a.get('dwell', 10.0))
            ),
        )
        self.table['load_route'] = (
            self.client(LoadPath, 'navigation/load_path'),
            lambda a: LoadPath.Request(path=route_path(config.sites_dir, a.get('file', ''))),
        )
        self.site = ''  # the active site (site/status), mapped by map_start
        node.create_subscription(SiteStatus, 'site/status', self.on_site, LATCHED)
        self.table['load_site'] = (  # another site resets localization: show its dock tag
            SiteLoader(self.client(LoadSite, 'site/load'), lambda: self.site),
            lambda a: (
                LoadSite.Request(**commands.load_site_fields(a)),
                commands.load_site_origin(a),
            ),
        )
        self.table['mapping_start'] = (
            self.client(StartMapping, 'mapping/start'),
            lambda a: StartMapping.Request(**commands.mapping_start_fields(a, self.site)),
        )
        save, stop = (self.client(Trigger, f'mapping/{n}') for n in ('save', 'stop'))
        self.table['mapping_stop'] = (SaveThenStop(save, stop), commands.mapping_stop_saves)
        self.add_params('inspection_set', config.inspection_node, commands.inspection_parameters)
        self.add_params('people_set', config.people_node, commands.people_parameters)
        self.add_params('nav_speed', config.navigation_node, self.speed_parameters)
        self.robot_commands = [name for name in config.robot_commands if name]
        prefix = config.robot_command_prefix.rstrip('/') + '/'
        for name in self.robot_commands:
            self.add_trigger(name, prefix + name)
        follower = config.navigation_node.rstrip('/')
        self.speed_client = self.client(GetParameters, f'{follower}/get_parameters')

    def on_site(self, msg: SiteStatus):
        """Keep the active site for map_start."""
        self.site = msg.site

    def client(self, srv_type, service: str):
        """Create a service client the executor waits on only while it has a request pending."""
        return self.node.create_client(srv_type, service, callback_group=self.group)

    def add_trigger(self, name: str, service: str):
        """Add a std_srvs/Trigger command."""
        client = self.client(Trigger, service)
        self.table[name] = (client, lambda _a: Trigger.Request())

    def add_params(self, name: str, node_name: str, pairs_of):
        """Add a command that sets live parameters of another node."""
        client = self.client(SetParameters, f'{node_name.rstrip("/")}/set_parameters')
        self.table[name] = (client, lambda a: set_parameters_request(pairs_of(a)))

    def speed_parameters(self, args: dict) -> list:
        """Return the follower's speed.cruise for a nav_speed command."""
        low, high = self.speed_range()
        return [(CRUISE, commands.patrol_speed(args.get('speed'), low, high))]

    def names(self) -> list[str]:
        """Every command the welcome lists."""
        return sorted([*self.table, *commands.LOCAL])


class SaveThenStop:
    """A client for mapping_stop: mapping/save first when asked, mapping/stop once it saved."""

    def __init__(self, save, stop):
        self.save, self.stop = save, stop
        self.srv_name = stop.srv_name

    def service_is_ready(self) -> bool:
        """Both services are up."""
        return self.save.service_is_ready() and self.stop.service_is_ready()

    def call_async(self, save: bool) -> Future:
        """Call save (if save) then stop; the future gets the failed save or the stop's answer."""
        result = Future()

        def stopped(future):
            try:
                result.set_result(future.result())
            except Exception as error:  # the server raised: the caller reports it
                result.set_exception(error)

        def saved(future):
            try:
                answer = future.result()
            except Exception as error:
                result.set_exception(error)
                return
            if not answer.success:  # not saved: keep mapping, nothing is lost
                result.set_result(answer)
                return
            self.stop.call_async(Trigger.Request()).add_done_callback(stopped)

        first = self.save if save else self.stop
        first.call_async(Trigger.Request()).add_done_callback(saved if save else stopped)
        return result


class SiteLoader:
    """load_site; origin: true sets no start point: the L1W takes its pose only from a dock tag."""

    def __init__(self, client, active):
        self.client = client
        self.active = active  # () -> the active site
        self.srv_name = client.srv_name

    def service_is_ready(self) -> bool:
        """site/load is up."""
        return self.client.service_is_ready()

    def call_async(self, job: tuple) -> Future:
        """Load (request, origin): origin on the active site is refused, on another one noted."""
        request, origin = job
        result = Future()
        if origin and request.site == self.active():  # the app's "Set di titik awal" reads only ok
            result.set_result(LoadSite.Response(success=False, message=commands.NOT_LOCALIZED))
            return result

        def loaded(future):
            try:
                answer = future.result()
            except Exception as error:  # the server raised: the caller reports it
                result.set_exception(error)
                return
            if origin and answer.success:  # the L1W takes its pose only from a dock tag
                answer.message = commands.origin_reply(request.site)
            result.set_result(answer)

        self.client.call_async(request).add_done_callback(loaded)
        return result


def speed_of(response) -> float | None:
    """Return speed.cruise of a GetParameters answer, None when it is not a double."""
    values = list(getattr(response, 'values', []) or [])
    if len(values) != 1 or values[0].type != ParameterType.PARAMETER_DOUBLE:
        return None
    return float(values[0].double_value)


class PatrolSpeed:
    """The follower's patrol speed for the handheld, asked one request at a time."""

    def __init__(self, client, speed_range):
        self.client = client
        self.speed_range = speed_range
        self.speed = None  # {target, min, max}; None without navigation
        self.asked = 0.0
        self.future = None

    def ask(self):
        """Ask for speed.cruise (no navigation running: no speed)."""
        self.asked = time.monotonic()
        if self.future is not None and not self.future.done():
            return
        if not self.client.service_is_ready():
            self.speed = None
            return
        self.future = self.client.call_async(GetParameters.Request(names=[CRUISE]))
        self.future.add_done_callback(self.on_answer)

    def on_answer(self, future):
        """Keep the follower's answer with the allowed range."""
        try:
            target = speed_of(future.result())
        except Exception:  # the node went away meanwhile: ask again later
            return
        if target is not None:
            low, high = self.speed_range()
            self.speed = {'target': round(target, 2), 'min': low, 'max': round(high, 2)}
