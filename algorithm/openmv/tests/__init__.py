"""Linux host regression for the deployed V4 camera and full STM32 coordinator.

Run: python3 algorithm/openmv/tests/__init__.py
Only the UART transport, sensor measurements, clock and actuators are simulated.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import types

ROOT = Path(__file__).resolve().parents[3]
STM = ROOT / 'STM32F4'
CODE = '452+321+254+312'


class Uart:
    def __init__(self, *args, **kwargs):
        self.input = bytearray()
        self.output = bytearray()

    def any(self):
        return len(self.input)

    def read(self, n):
        chunk = self.input[:n]
        del self.input[:n]
        return chunk

    def write(self, data):
        self.output.extend(data)
        return len(data)


def camera_modules():
    sys.path.insert(0, str(ROOT / 'algorithm/openmv/openmv_all'))
    sys.modules['machine'] = types.SimpleNamespace(UART=Uart)
    import main
    return main


class QrImage:
    def __init__(self, code):
        self.code = code

    def to_grayscale(self, copy=True):
        return self

    def find_qrcodes(self):
        return [types.SimpleNamespace(payload=self.code)]


def compile_host(binary, uncalibrated):
    args = [os.environ.get('CC', 'gcc'), '-std=c99', '-Wall', '-Wextra', '-Werror',
            '-DTEST_FULL_MISSION', '-Itests/race/stubs', '-IConfig', '-IControl',
            '-IApp', '-IHardware', '-include', 'tests/race/stubs/board.h',
            '-include', 'tests/race/stubs/config.h']
    if uncalibrated:
        args.append('-DTEST_UNCALIBRATED')
    subprocess.run(args + ['tests/race/test_app.c', 'App/race_fsm.c', 'App/app_race.c',
                           'App/race_ui.c', 'App/app_pick_fsm.c', 'App/app_pick_motion.c',
                           'App/race_task_plan.c', 'Hardware/vision.c', '-lm', '-o', str(binary)],
                   cwd=STM, check=True)


class Peer:
    def __init__(self, camera, case):
        self.case = case
        self.now = 0
        time.ticks_ms = lambda: self.now
        time.ticks_diff = lambda a, b: a-b
        self.link = camera.V4Link()
        self.screen = (0, 0, '')
        self.app = camera.ElectricalApp(self.link, self)
        self.app.observed_point = self.measure
        self.camera = camera
        self.raw_requests = []
        self.dropped = set()
        self.offline = None
        self.last_request = None
        self.last_pong = None
        self.confirmed_ack = set()
        self.scans = set()
        self.last_wire = None
        self.awaiting = {}
        self.max_ack_ms = 0
        self.events = []
        self.replies = {}
        self.places = 0
        self.picks = 0

    def update(self, board, state):
        self.screen = (board.picks, board.places, state)

    def measure(self, img, now, mode, color, ring, slot):
        request = self.app.observation[1]
        if self.case == 'vision_timeout':
            return 0, None
        if self.case == 'calibration':
            return 2, None
        if mode == 1 and request not in self.raw_requests:
            self.raw_requests.append(request)
        if self.case == 'local_boundary' and mode == 1:
            return 1, (250, 190)
        if self.case in ('retry', 'search_limit') and mode == 1:
            if len(self.raw_requests) == 1 or self.case == 'search_limit':
                return 0, None
            if len(self.raw_requests) == 2:
                return 1, (183, 190)
        # Mode 5 only occurs after a first-batch storage placement.
        if mode == 5 and self.case in ('retry', 'unsafe_place'):
            return 1, (178 if self.case == 'retry' else 220, 120)
        return 1, (160, 190 if mode == 1 else 120)

    def tx(self, payload):
        raw = payload.encode()
        self.link.uart.input.extend(raw if raw == b'R' else raw+b'\n')
        if raw == b'R':
            return
        body = payload.split(',', 2)[2].split('*')[0]
        if body.startswith(('OBS_END,', 'PROGRESS,', 'ACK,QR,', 'CANCEL,QR,')):
            self.awaiting.setdefault(body, self.now)

    def observe_tick(self, state, index, routes, commands, lifting):
        app, case = self.app, self.case
        if case == 'silent_drive' and routes and self.offline is None:
            self.offline = self.now
        if case == 'silent_arm' and lifting and self.offline is None:
            self.offline = self.now
        if case in ('silent_wait', 'old_pong', 'reboot') and app.observation and self.offline is None:
            self.offline = self.now
            if case == 'reboot':
                self.link.tx_seq = 0
                self.app = self.camera.ElectricalApp(self.link, self)
                app = self.app
        if self.last_request:
            start, old_routes, old_commands, key = self.last_request
            if key not in self.confirmed_ack and state != 3:
                assert (routes, commands) == (old_routes, old_commands), 'motion before OBS_END ACK'
        app.commands(self.now)
        if app.state == 'QR':
            self.scans.add(app.session)
        code = '111+123+111+123' if case in ('retry','no_qr') and (app.session < 3 or case == 'no_qr') else CODE
        app.frame(QrImage(code), self.now)
        data = bytes(self.link.uart.output)
        self.link.uart.output.clear()
        outgoing = []
        for wire in data.splitlines(keepends=True):
            body = wire.decode().split(',', 2)[2].split('*')[0]
            parts = body.split(',')
            if case == 'job_ack_lost' and parts[:2] == ['ACK','JOB']:
                continue
            if case == 'retry' and parts[0] == 'OBSERVED':
                # A stale observation with a fresh sequence is still stale.
                outgoing.append(self.link.encode(('OBSERVED', parts[1], int(parts[2])-1,
                                                   parts[3], 2, 0, 0)))
                wire = self.link.encode(parts)
            if case == 'retry' and parts[0] == 'QR':
                outgoing.append(self.link.encode(('QR', CODE, app.session-1)))
                # The added frame uses a later wire sequence. Re-encode the
                # genuine reading so it remains newer.
                wire = self.link.encode(parts)
            if parts[0] == 'PONG':
                if case == 'no_peer':
                    continue
                if case == 'intermittent' and self.last_pong and self.now-self.last_pong < 500:
                    continue
                self.last_pong = self.now
            key = None
            if parts[:2] == ['ACK','OBS_END']:
                key = ','.join(parts[1:])
                if not self.last_request or self.last_request[-1] != key:
                    self.last_request = (self.now, routes, commands, key)
            elif parts[:2] == ['ACK','PROGRESS']:
                key = ','.join(parts[1:])
            elif parts[:2] == ['ACK','CANCEL']:
                key = 'CANCEL,QR,'+parts[2]
            elif parts[:2] == ['DONE','QR']:
                key = 'ACK,QR,'+parts[2]
            if key:
                self.replies[key] = self.replies.get(key, 0) + 1
            if case == 'retry' and key and key not in self.dropped:
                self.dropped.add(key)
                continue
            if case == 'lost_end' and parts[:2] == ['ACK','OBS_END']:
                continue
            if case == 'lost_final' and parts[:2] == ['ACK','PROGRESS'] and parts[-1]=='1':
                continue
            if self.offline is not None and case != 'reboot':
                if case == 'old_pong' and parts[0] == 'PONG':
                    outgoing.append(self.link.encode(('PONG', 0, parts[2], app.boot_id)))
                    outgoing.append(self.link.encode(('PONG', parts[1], (int(parts[2])-1)&65535, app.boot_id)))
                continue
            if key and key in self.awaiting:
                self.max_ack_ms = max(self.max_ack_ms, self.now-self.awaiting.pop(key))
                self.confirmed_ack.add(key)
            outgoing.append(wire)
            if case == 'retry' and self.last_wire is not None:
                outgoing.append(self.last_wire)  # Replay an older wire sequence.
            self.last_wire = wire
        return b''.join(outgoing).decode()+'END\n'


def expected_actions():
    rows = []
    base = dict(zip('452', '321'))
    for batch, (colors, rings) in enumerate((('452','321'),('254','312'))):
        for kind in (0,1,2,3,4,5 if batch == 0 else 7,6 if batch == 0 else 8):
            if kind in (1,4,6,8):
                # The transfer to batch two belongs to that next batch.
                rows.append((kind, 1 if kind == 6 else batch, 0, 0, 0))
            else:
                for slot, (color, ring) in enumerate(zip(colors, rings)):
                    position = 0 if kind == 0 else int(base[color] if kind == 7 else ring)
                    rows.append((kind, batch, slot, int(color), position))
    return rows


def run_case(binary, case, camera):
    peer = Peer(camera, case)
    expected = expected_actions()
    result = None
    with subprocess.Popen([str(binary),case], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, bufsize=1) as process:
        try:
            for line in process.stdout:
                name, payload = line.rstrip().split(' ', 1)
                if name == 'TX':
                    peer.tx(payload)
                elif name == 'TICK':
                    peer.now, *status = map(int,payload.split())
                    process.stdin.write(peer.observe_tick(*status))
                    process.stdin.flush()
                elif name == 'EVENT':
                    elapsed, index, *args = map(int,payload.split())
                    action = tuple(args[:5])
                    if action[0] in (0,3):
                        peer.picks += 1
                    elif action[0] in (2,5,7):
                        peer.places += 1
                    assert index == len(peer.events) and action == expected[index], (case, index, action)
                    assert tuple(args[5:]) == (peer.picks, peer.places)
                    peer.events.append(index)
                    print(case, line.rstrip())
                elif name == 'RESULT':
                    result = tuple(map(int,payload.split()))
        finally:
            process.stdin.close()
        assert process.wait()==0 and result, (case,result)
    state,error,index,picks,places,zone,degraded,finish = result
    errors = {'uncalibrated':1,'no_qr':3,'silent_drive':5,'silent_wait':5,'silent_arm':5,
              'old_pong':5,'job_ack_lost':5,'reboot':5,'lost_end':5,'lost_final':5,'boundary':7,
              'vision_timeout':8,'unsafe_place':8,'calibration':8,'search_limit':8,'local_boundary':7,
              'lift':9,'holder':9,'grip':9,'tray':9,'no_progress':10,'slip':11}
    assert error == errors.get(case,0), (case,result)
    if case=='no_peer':
        assert (state,index,picks,places)==(0,0,0,0)
    elif error:
        assert state==3
        if peer.offline is not None:
            assert 0 <= finish-peer.offline <= 1000, (case,finish-peer.offline)
        if case=='lost_final':
            assert index==29 and (picks,places)==(12,12)
        if case=='no_qr':
            assert len(peer.scans)==3 and not peer.events
    else:
        assert (state,index,picks,places)==(2,30,12,12) and peer.screen==(12,12,'DONE')
        assert zone == (2 if case=='zone2' else 1)
        if case=='retry':
            assert len(peer.scans)==3 and len(peer.raw_requests)>6 and degraded == 0b111000
            assert peer.dropped and all(peer.replies[key]>=2 for key in peer.dropped)
    waits = [max(0, finish-start) for start in peer.awaiting.values()]
    max_wait = max([peer.max_ack_ms] + waits)
    print(f'PASS {case} state={state} fault={error} steps={index} picks={picks} places={places}'
          f' elapsed_ms={finish} max_confirmation_wait_ms={max_wait}', flush=True)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('cases', nargs='*')
    cases = cli.parse_args().cases or ('zone1','zone2','retry','no_qr','lost_end','lost_final',
        'silent_drive','silent_arm','silent_wait','old_pong','job_ack_lost','reboot','lift','holder','grip','tray',
        'vision_timeout','calibration','unsafe_place','search_limit','local_boundary','uncalibrated','no_peer','intermittent','boundary','slip','no_progress')
    camera = camera_modules()
    with tempfile.TemporaryDirectory() as tmp:
        built = {}
        for case in cases:
            locked = case=='uncalibrated'
            if locked not in built:
                built[locked] = Path(tmp)/('locked' if locked else 'race')
                compile_host(built[locked],locked)
            run_case(built[locked],case,camera)


if __name__ == '__main__':
    main()
