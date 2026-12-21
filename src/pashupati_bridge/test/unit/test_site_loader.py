from __future__ import annotations

from types import SimpleNamespace as NS

from rclpy.task import Future

from pashupati_bridge.utils.clients import SiteLoader


def loader(client, active='hall'):
    return SiteLoader(client, lambda: active)


class FakeClient:
    srv_name = '/site/load'

    def __init__(self, success, message):
        self.answer, self.sent = NS(success=success, message=message), []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.sent.append(request)
        future = Future()
        future.set_result(self.answer)
        return future


def test_origin_still_loads_but_says_not_localized():
    client = FakeClient(True, 'loaded lobby: map, 1 tags, 3 routes')
    answer = loader(client).call_async((NS(site='lobby'), True)).result()
    assert client.sent[0].site == 'lobby' and answer.success
    assert answer.message.startswith('loaded lobby, not localized: ')


def test_without_origin_or_on_failure_the_answer_is_kept():
    loaded = loader(FakeClient(True, 'loaded lobby: map')).call_async((NS(site='lobby'), 0))
    assert loaded.result().message == 'loaded lobby: map'
    refused = loader(FakeClient(False, "no site 'x'")).call_async((NS(site='x'), True))
    assert not refused.result().success and refused.result().message == "no site 'x'"


def test_origin_on_the_active_site_is_refused_without_a_call():
    client = FakeClient(True, 'loaded hall: map')
    answer = loader(client).call_async((NS(site='hall'), True)).result()
    assert not client.sent and not answer.success
    assert answer.message.startswith('not localized: ')
