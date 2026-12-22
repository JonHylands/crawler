"""The clock from the phone: urc_web's /urc/clock, and when PhoneClock uses it."""
import json
import os
import types
import urllib.request

import pytest

from autonomy import runinfo
from autonomy.phoneclock import PhoneClock
from autonomy.urc_web import URCWebServer

HERE = os.path.dirname(os.path.abspath(__file__))
URC_LARGE = os.path.join(HERE, '..', '..', '..', 'urc-large', 'web', 'urc_web.py')
PI_NOW = 1790000000.0       # where the Pi's clock stopped
PHONE_MS = 1798000000000    # the real time, from the phone


@pytest.fixture(autouse=True)
def fresh_source(monkeypatch):
    monkeypatch.setattr(runinfo, '_clock_set_from', None)


def make(source='unsynced', busy=False, command=('set',), code=0):
    ran = []

    def run(args):
        ran.append(args)
        return types.SimpleNamespace(returncode=code, stderr='no')
    return PhoneClock(list(command) if command else None, busy=lambda: busy, clock=lambda: PI_NOW,
                      run=run, source=lambda: source), ran


def test_sets_an_unsynced_clock():
    clock, ran = make()
    assert clock.offer(PHONE_MS)
    assert ran == [['set', '@1798000000.000']]


@pytest.mark.parametrize('options', [{'source': 'ntp'}, {'source': 'gps'}, {'busy': True}, {'command': None}])
def test_leaves_a_good_clock_a_mission_and_the_sim(options):
    clock, ran = make(**options)
    assert not clock.offer(PHONE_MS)
    assert ran == []


@pytest.mark.parametrize('value', [None, 'soon', 0, 1000, float('nan'), 1e300, PI_NOW * 1000 + 1500])
def test_nonsense_and_close_enough_are_ignored(value):
    clock, ran = make()
    assert not clock.offer(value)
    assert ran == []


def test_the_run_header_says_phone_until_the_network_syncs(monkeypatch):
    synced = ['no']
    monkeypatch.setattr(runinfo.subprocess, 'run', lambda *a, **k: types.SimpleNamespace(stdout=synced[0] + '\n'))
    assert runinfo.clock_source() == 'unsynced'
    failed, _ = make(code=1)
    assert not failed.offer(PHONE_MS)
    assert runinfo.clock_source() == 'unsynced'
    clock, _ = make()
    assert clock.offer(PHONE_MS)
    assert runinfo.clock_source() == 'phone'
    synced[0] = 'yes'
    assert runinfo.clock_source() == 'ntp'


def test_the_page_reaches_the_clock():
    offered = []
    server = URCWebServer('CRAWLER', lambda p: None, host='127.0.0.1', port=0, log=lambda m: None)
    server.start()
    server.on_clock = offered.append        # set after the start, as on the robot
    try:
        url = 'http://127.0.0.1:{}/urc/clock'.format(server.httpd.server_address[1])
        with urllib.request.urlopen(urllib.request.Request(url, json.dumps({'ms': PHONE_MS}).encode()), timeout=5) as f:
            assert f.status == 204
        for _ in range(100):                # it answers before it hands the time on
            if offered:
                break
            import time
            time.sleep(0.01)
    finally:
        server.close()
    assert offered == [PHONE_MS]


@pytest.mark.skipif(not os.path.isfile(URC_LARGE), reason='no urc-large beside this repo')
def test_urc_web_is_urc_larges():
    ours = open(os.path.join(HERE, '..', 'autonomy', 'urc_web.py')).read()
    assert ours == open(URC_LARGE).read(), 'copy urc-large/web/urc_web.py to python/autonomy/urc_web.py'
