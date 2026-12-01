"""OpenMV H7 Plus · 2027 智能搬运初赛入口。

同目录文件为 main.py、config.py、tools.py、serial.py。在 IDE 中运行本文件。
上电独立自启时，把这四个文件一同放进 OpenMV 的启动盘根目录。
默认对接 architecture-v2 电控。旧主控可在 config.py 选择 V5。
"""
import gc
import math
import os
import sys
import time

BUILD_ID = 'CL-H7P-OMV5-R2'


def _add_project_directory():
    # IDE 直接执行脚本时可能不提供 __file__，板内同级模块仍需可导入。
    filename = globals().get('__file__') or ''
    # Prefer the entry file's directory; IDE execution may only have <stdin>.
    if '/' in filename:
        folders = [filename.rsplit('/', 1)[0] or '/']
    else:
        folders = ['.', '/flash', '/sd', '/', 'openmv_all', 'openmv',
                   '/sd/openmv', '/flash/openmv']
    for directory in folders:
        try:
            os.stat(directory + '/tools.py')
            os.stat(directory + '/serial.py')
            os.stat(directory + '/config.py')
        except OSError:
            continue
        sys.path.insert(0, directory)
        return directory
    raise RuntimeError('Deploy main.py, config.py, serial.py and tools.py together')


PROJECT_DIR = _add_project_directory()
import config as C
import serial as serial_module
import tools as vision_tools

print('CAR-LINUX', BUILD_ID, 'dir:', PROJECT_DIR)
for module in (C, serial_module, vision_tools):
    print('MODULE', module.__name__, getattr(module, '__file__', '?'),
          getattr(module, 'BUILD_ID', 'OLD'))
    if getattr(module, 'BUILD_ID', None) != BUILD_ID:
        raise RuntimeError('Mixed OpenMV files: sync all four and reset the board')

from serial import SerialLink, V4Link
from tools import Camera, MaterialDetector, Mission, Panel, SourceStation, StablePoint, StationVision, near


class App:
    def __init__(self, link, panel):
        self.link = link
        self.panel = panel
        self.materials = MaterialDetector()
        self.stations = StationVision(self.materials)
        self.token = 0
        self.reset('READY')

    def reset(self, state):
        if getattr(self, 'disk_visible', False):
            self.link.send('DISK', 0)
        self.job = Mission()
        self.state = state
        self.repeat_seq = False
        self.source = None
        self.disk_visible = False
        self.slot_tx = None
        self.armed = False
        self.obj_track = None
        self.retry_obj = False
        self.stable = StablePoint()
        self.offer = None
        self.used = None
        self.last_result = None
        self.report_at = None
        self.panel.update(self.job, self.state)

    def send_seq(self, now):
        self.link.send('SEQ', *''.join(self.job.groups))
        self.seq_at = now

    def scan(self, img, now):
        if self.job.scan(img):
            self.source = SourceStation(self.job.groups[0], self.materials)
            self.state = 'RAW'
            self.repeat_seq = True
            self.send_seq(now)

    def legacy_command(self, command, now):
        name = command[0]
        if command == ('ARM', 1):
            self.repeat_seq = False
            self.armed = bool(self.state == 'RAW' and self.disk_visible
                              and self.slot_tx is not None
                              and time.ticks_diff(now, self.slot_tx) <= C.MAX_FRAME_GAP_MS)
            self.link.send('ARM_OK', int(self.armed))
        elif command == ('ARM', 0):
            self.armed = self.retry_obj = False
            self.link.send('ARM_OK', 0)
        elif name == 'TAKE' and self.state in ('OFFER', 'TAKING'):
            self.state = 'TAKING'
            self.link.send('TAKE_OK')
        elif name == 'K' and self.state == 'TAKING':
            self.job.confirm()
            self.armed = False
            self.obj_track = None
            self.state = 'RAW' if self.job.step <= 3 else 'WAIT'
            if self.state == 'WAIT':
                self.link.send('BATCH1_DONE')
                self.disk_visible = False
                self.source = None
        elif name == 'B' and self.state in ('OFFER', 'TAKING'):
            self.state = 'RAW'
            self.armed = self.retry_obj = False
            self.obj_track = None
            self.link.send('ARM_OK', 0)
        # GROUP_DONE 只通知批次结束。每件已由完成回执 K 计数。

    def source_sample(self, img, now, legacy):
        color = self.job.current()[2]
        candidate = self.source.observe(img, color, now)
        slot = self.source.slot
        visible = slot is not None
        if legacy and visible != self.disk_visible:
            self.link.send('DISK', int(visible))
            if not visible:
                self.armed = False
            self.slot_tx = None
        if not legacy and self.disk_visible and not visible:
            self.link.send('RAW_LOST', self.job.step)
            self.slot_tx = None
        self.disk_visible = visible
        if visible and (self.slot_tx is None or time.ticks_diff(now, self.slot_tx) >= C.REPORT_MS):
            if legacy:
                self.link.send('SLOT', slot[0], slot[1], self.source.radius)
            else:
                self.link.send('RAW_SLOT', self.job.step, slot[0], slot[1], self.source.radius)
            self.slot_tx = now
        if not visible or not near(slot, (C.PICK_TARGET_X, C.PICK_TARGET_Y), C.PICK_SLOT_TOL_PX):
            return None
        return candidate

    def legacy_frame(self, img, now):
        if self.repeat_seq and time.ticks_diff(now, self.seq_at) >= C.SEQ_REPEAT_MS:
            self.send_seq(now)
        if self.state == 'TAKING':
            return  # Occlusion during a confirmed pickup is expected.
        face = self.source_sample(img, now, True)
        if self.state == 'OFFER':
            if time.ticks_diff(now, self.obj_since) >= C.OBJ_TAKE_TIMEOUT_MS:
                self.state = 'RAW'
                self.armed = self.retry_obj = False
                self.link.send('ARM_OK', 0)
                return
            if (not self.retry_obj or not face or face[3] != self.obj_track or
                    time.ticks_diff(now, self.obj_tx) < C.OBJ_RETRY_MS):
                return
        elif not (face and self.armed):
            return
        else:
            self.state = 'OFFER'
            self.armed = False
            self.retry_obj = True
            self.obj_since = now
            self.obj_track = face[3]
        x, y, r, _ = face
        self.link.send('OBJ', self.job.current()[2], x, y, 2 * r, 2 * r, int(round(math.pi * r * r)), 0)
        self.obj_tx = now

    def at_station(self, step):
        if not (4 <= step <= 25 and step == self.job.step and self.job.current()):
            self.link.send('ERR', 'STEP')
            return
        if self.state == 'WAIT':
            if step == 13 and self.source is None:
                self.source = SourceStation(self.job.groups[2], self.materials)
            self.state = 'LOOK'
            self.clear_offer()
        self.link.send('AT_OK', step)

    def clear_offer(self):
        self.stable.reset()
        self.offer = None
        self.report_at = None

    def station_frame(self, img, now):
        op, station, color, ring = self.job.current()
        if station == 'RAW':
            face = self.source_sample(img, now, False)
            point = face[:2] if face else None
        elif op == 'PLACE':
            point = self.stations.empty_ring(img, ring)
        elif op in ('PICK', 'STACK'):
            point = self.stations.occupied_ring(img, station, ring, color)
        else:
            point = self.stations.blue_home(img)
        point = self.stable.update(point, now)
        if point is None:
            if self.offer is not None:
                self.link.send('LOST', self.job.step, self.offer)
            self.offer = None
            return
        if self.offer is None:
            self.token += 1
            self.offer = self.token
            self.report_at = None
        self.offer_at = now
        if self.report_at is None or time.ticks_diff(now, self.report_at) >= C.REPORT_MS:
            self.link.send('OBS', self.job.step, self.offer, op, station, color, ring, point[0], point[1])
            self.report_at = now

    def use_offer(self, step, token, now):
        if self.state == 'ACT' and self.used == (step, token):
            self.link.send('USE_OK', step, token)
        elif (self.state == 'LOOK' and step == self.job.step and token == self.offer
              and time.ticks_diff(now, self.offer_at) <= C.MAX_FRAME_GAP_MS):
            self.used = (step, token)
            self.state = 'ACT'
            self.link.send('USE_OK', step, token)
        else:
            self.link.send('ERR', 'STALE')

    def result(self, step, token, outcome):
        key = (step, token, outcome)
        if key != self.last_result:
            if self.state != 'ACT' or self.used != (step, token) or outcome not in ('OK','FAIL'):
                self.link.send('ERR', 'RESULT')
                return
            if outcome == 'OK':
                self.job.confirm()
            self.state = 'DONE' if not self.job.current() else 'WAIT'
            self.used = None
            self.clear_offer()
            self.last_result = key
        self.link.send('RESULT_OK', step, token, outcome, self.job.picks, self.job.places)

    def commands(self, now):
        for command in self.link.poll():
            name = command[0]
            if name == 'RESET':
                self.reset('QR')
            elif name in ('K', 'B', 'TAKE', 'ARM', 'GROUP_DONE'):
                self.legacy_command(command, now)
            elif name == 'STATUS':
                self.link.send('STATE', self.job.step, self.state, self.job.picks, self.job.places)
            elif name == 'AT':
                self.at_station(command[1])
            elif name == 'USE':
                self.use_offer(command[1], command[2], now)
            elif name == 'RESULT':
                self.result(command[1], command[2], command[3])
            else:
                self.link.send('ERR', 'CMD')

    def frame(self, img, now):
        if self.state == 'QR':
            self.scan(img, now)
        elif self.state in ('RAW', 'OFFER', 'TAKING'):
            self.legacy_frame(img, now)
        elif self.state == 'LOOK':
            self.station_frame(img, now)
        self.panel.update(self.job, self.state)


class ElectricalApp:
    """按 STM32 的会话工作。同一份相机识别器供两种主控使用。"""
    def __init__(self, link, panel):
        self.link = link
        self.panel = panel
        self.materials = MaterialDetector()
        self.stations = StationVision(self.materials)
        self.reset()
        self.boot_id = int.from_bytes(os.urandom(4), 'little') or 1
        self.link.send('READY', 'IDLE', self.boot_id)

    def reset(self):
        self.board = Mission()
        self.source = None
        self.mission_session = 0
        self.closed_qr = None
        self.closed_obs = 0
        self.observation = None
        self.idle()

    def idle(self):
        self.state = 'IDLE'
        self.observation = None
        self.request = None
        self.session = 0
        self.step = 0
        self.wait_step = False
        self.last_report = None
        self.qr = None
        self.stable = StablePoint()

    @staticmethod
    def number(s, low, high):
        if not s.isdigit() or len(s) > 5 or not low <= int(s) <= high:
            raise ValueError('FORMAT')
        return int(s)

    def start(self, command, scan_prefix):
        if self.request == command and not scan_prefix:
            self.link.send(*self.accept)
            return
        if self.state != 'IDLE' and not scan_prefix:
            raise ValueError('BUSY')
        if command[0] == 'ALIGN':
            if len(command) != 3:
                raise ValueError('FORMAT')
            ring = self.number(command[1], 1, 3)
            session = self.number(command[2], 1, 65535)
            self.idle()
            self.target, self.session = ring, session
            self.state = 'RING'
            self.accept = ('ACK', 'ALIGN', ring, session)
        else:
            if len(command) not in (2, 3, 4):
                raise ValueError('FORMAT')
            job = self.number(command[1], 1, 255)
            if job not in (1, 40, 41):
                raise ValueError('UNSUPPORTED_JOB')
            session = 0
            tx = ty = C.PICK_SLOT_TOL_PX
            if len(command) == 3:
                if job != 1:
                    raise ValueError('FORMAT')
                session = self.number(command[2], 0, 65535)
            elif len(command) == 4:
                tx = self.number(command[2], 1, 100)
                ty = self.number(command[3], 1, 100)
            if job == 41 and (self.source is None or not self.source.disk.locked):
                raise ValueError('AREA_REQUIRED')
            self.idle()
            self.session = session
            self.tol_x, self.tol_y = tx, ty
            if job == 1:
                self.state = 'QR'
                self.board = Mission()
                self.mission_session = session
                self.closed_qr = None
                self.closed_obs = 0
                self.source = None
            elif job == 40:
                self.state = 'AREA'
                colors = self.board.groups[0] if self.board.groups else range(1, 7)
                self.source = SourceStation(colors, self.materials)
            else:
                self.state = 'MATERIAL'
                self.source.tracker.clear()
                self.source.track_id = None
            self.accept = ('ACK', 'JOB', job, session) if job == 1 and session else ('ACK', 'JOB', job)
        self.request = command
        self.link.send(*self.accept)

    def begin_observation(self, cmd):
        if len(cmd) != 7 or not self.board.groups:
            raise ValueError('OBS_FORMAT')
        session = self.number(cmd[1], 1, 65535)
        request = self.number(cmd[2], 1, 65535)
        mode = self.number(cmd[3], 1, 10)
        color = self.number(cmd[4], 0, 6)
        ring = self.number(cmd[5], 0, 3)
        slot = self.number(cmd[6], 0, 2)
        if session != self.mission_session or self.state not in ('IDLE', 'OBSERVE'):
            raise ValueError('OBS_SESSION')
        if mode in (1,2,4,5,6,7,8,9) and color not in range(1,7):
            raise ValueError('OBS_COLOR')
        if mode in (3,4,5,8,9) and ring not in (1,2,3):
            raise ValueError('OBS_RING')
        key = (session, request, mode, color, ring, slot)
        if self.observation == key:
            return  # retry is idempotent; do not reset temporal confirmation
        if request <= self.closed_obs:
            return
        if self.observation is not None:
            raise ValueError('OBS_BUSY')
        self.observation = key
        self.state = 'OBSERVE'
        self.stable = StablePoint()
        self.obs_since = None
        self.obs_origin = None
        self.last_report = None
        if mode == 1:
            if self.source is None:
                self.source = SourceStation(self.board.groups[0], self.materials)
            else:
                self.source.tracker.clear()
                self.source.track_id = None

    def command(self, cmd):
        name = cmd[0]
        if name == 'PING' and len(cmd) == 3:
            session = self.number(cmd[1], 0, 65535)
            token = self.number(cmd[2], 0, 65535)
            if session == self.mission_session or (session == 0 and self.state in ('IDLE', 'DONE')):
                self.link.send('PONG', session, token, self.boot_id)
        elif name == 'OBSERVE':
            self.begin_observation(cmd)
        elif name == 'OBS_END' and len(cmd) == 3:
            session = self.number(cmd[1], 1, 65535)
            request = self.number(cmd[2], 1, 65535)
            if session != self.mission_session:
                return
            if self.observation and (session, request) == self.observation[:2]:
                self.idle()
                self.closed_obs = request
            if request == self.closed_obs:
                self.link.send('ACK', 'OBS_END', session, request)
        elif name == 'PROGRESS' and len(cmd) == 5:
            session = self.number(cmd[1], 1, 65535)
            picks = self.number(cmd[2], 0, 12)
            places = self.number(cmd[3], 0, 12)
            done = self.number(cmd[4], 0, 1)
            if session != self.mission_session or not self.board.groups:
                raise ValueError('PROGRESS_SESSION')
            if picks < self.board.picks or places < self.board.places:
                return
            if (done and (picks, places) != (12, 12)) or (self.state == 'DONE' and not done):
                return
            self.board.picks, self.board.places = picks, places
            self.board.step = min(25, picks + places + 1)
            if done:
                self.state = 'DONE'
            self.panel.update(self.board, self.state)
            self.link.send('ACK', 'PROGRESS', session, picks, places, done)
        elif name in ('JOB', 'SCAN_BEGIN', 'ALIGN'):
            request = ('JOB',) + cmd[1:] if name == 'SCAN_BEGIN' else cmd
            self.start(request, name == 'SCAN_BEGIN')
        elif cmd == ('RESET',):
            self.reset()
            self.link.send('IDLE')
        elif name == 'CANCEL' and len(cmd) == 3 and cmd[1] == 'QR':
            session = self.number(cmd[2], 1, 65535)
            if session == self.mission_session and self.state in ('QR', 'IDLE'):
                self.idle()
                self.link.send('ACK', 'CANCEL', session)
        elif cmd == ('CANCEL',):
            self.idle()
            self.source = None
            self.link.send('IDLE')
        elif cmd == ('STATUS',):
            self.link.send('STATUS', self.state)
        elif name == 'ACK' and len(cmd) == 3 and cmd[1] == 'QR':
            session = self.number(cmd[2], 0, 65535)
            if self.state == 'QR' and self.qr is not None and session == self.session:
                self.idle()
                self.closed_qr = session
            if self.closed_qr == session:
                if session:
                    self.link.send('DONE', 'QR', session)
                else:
                    self.link.finish('DONE', 'QR')
        elif name == 'STEP_DONE' and len(cmd) == 3:
            step = self.number(cmd[1], 0, 65535)
            if self.state == 'RING' and self.wait_step and step == self.step and cmd[2] in ('0', '1'):
                self.step = (self.step + 1) & 65535
                self.wait_step = False
                self.last_report = None
                self.stable.reset()
        elif name == 'ARRIVED' and len(cmd) == 7 and cmd[1] == 'RING':
            if (self.state == 'RING' and self.wait_step and
                    self.number(cmd[2], 1, 3) == self.target and
                    self.number(cmd[5], 1, 65535) == self.session and
                    self.number(cmd[6], 1, 255) > 0 and
                    (int(cmd[3]), int(cmd[4])) == self.last_error_px):
                self.idle()
                self.link.send('IDLE')
        else:
            raise ValueError('UNKNOWN_CMD')

    def commands(self, now):
        for cmd in self.link.poll():
            try:
                self.command(cmd)
            except ValueError as exc:
                self.link.send('ERR', str(exc))

    def due(self, now):
        return self.last_report is None or time.ticks_diff(now, self.last_report) >= C.REPORT_MS

    def qr_frame(self, img, now):
        if self.qr is None and self.board.scan(img):
            self.qr = '+'.join(self.board.groups)
        if self.qr and self.due(now):
            if self.session:
                self.link.send('QR', self.qr, self.session)
            else:
                self.link.send('QR', self.qr)
            self.last_report = now

    def ring_frame(self, img, now):
        if self.wait_step:
            return
        point = self.stable.update(self.stations.empty_ring(img, self.target), now)
        if point is None:
            if self.due(now):
                self.link.send('LOST', 'RING', self.target)
                self.last_report = now
            return
        cx, cy = point
        dx, dy = cx-C.RING_TARGET_X, cy-C.RING_TARGET_Y
        self.last_error_px = (dx, dy)
        self.link.send('POS', 'RING', self.target, dx, dy, cx, cy, self.session, self.step)
        self.wait_step = True

    def material_frame(self, img, now):
        # Return a real tracking measurement, never a projected slot or stale centroid.
        face = self.source.observe(img, None, now)
        if face is None:
            if self.due(now):
                self.link.send('LOST', 'MATERIAL', 0)
                self.last_report = now
            return
        cx, cy = face[:2]
        dx, dy = cx-C.PICK_TARGET_X, cy-C.PICK_TARGET_Y
        if abs(dx) <= self.tol_x and abs(dy) <= self.tol_y:
            self.link.finish('ARRIVED', 'MATERIAL', 0, dx, dy)
            self.idle()
        elif self.due(now):
            self.link.send('POS', 'MATERIAL', 0, dx, dy, cx, cy)
            self.last_report = now

    @staticmethod
    def view_roi(img, window):
        if window is None or len(window) != 3:
            return None
        u,v,r = window
        if r <= 0 or u-r < 0 or v-r < 0 or u+r >= img.width() or v+r >= img.height():
            return None
        return (u-r,v-r,2*r+1,2*r+1)

    def color_face(self, img, roi, color, radius=None):
        gray = img.to_grayscale(copy=True)
        blobs = self.materials.color_blobs(img, roi)
        faces = self.materials.material_candidates(img,gray,None,blobs)
        if len(faces) != 1 or faces[0][0] != color:
            return None
        f=faces[0]
        if radius is not None and not radius[0] <= f[3] <= radius[1]:
            return None
        return f[1],f[2]

    def observed_point(self,img,now,mode,color,ring,slot):
        # status 2 means explicit uncalibrated; never substitute a guessed window.
        if mode == 1:
            disk,_,_=self.source.disk_sample(img)
            return (1,self.source.slot) if disk and self.source.slot else (0,None)
        if mode == 2:
            roi=self.view_roi(img,C.RAW_CLOSE_WINDOW)
            if roi is None or C.RAW_CLOSE_TARGET is None:
                return 2,None
            blobs=img.find_blobs([C.MATERIAL_THRESHOLDS[color]],roi=roi,
                                 pixels_threshold=C.BLOB_PIXELS_MIN,merge=False)
            if len(blobs)!=1:
                return 0,None
            b=blobs[0]; point=(b.cx(),b.cy())
            if not near(point,C.RAW_CLOSE_TARGET,C.RAW_CLOSE_TOL_PX):
                return 0,None
            return 1,point
        if mode == 3:
            # Number alone does not prove the ring is empty.
            p=self.stations.empty_ring(img,ring)
            if p is None:
                return 0,None
            gray=img.to_grayscale(copy=True)
            window=self.stations.ring_window(gray,ring)
            roi=self.view_roi(img,window)
            if roi is None:
                return 0,None
            faces=self.materials.material_candidates(img,gray,None,self.materials.color_blobs(img,roi))
            if faces:
                return 0,None
            return 1,p
        if mode in (4,5,8,9):
            station='ROUGH' if mode==4 else 'STORE'
            p=self.stations.occupied_ring(img,station,ring,color)
            if p is None:
                return 0,None
            if mode in (8,9):
                lo,hi=C.STACK_BASE_RADIUS,C.STACK_TOP_RADIUS
                if not lo or not hi or lo[0]>lo[1] or hi[0]>hi[1] or not (lo[1]<hi[0] or hi[1]<lo[0]):
                    return 2,None
                window=C.COVERED_WINDOWS['STORE'][ring]
                roi=self.view_roi(img,window)
                if roi is None:
                    return 2,None
                p=self.color_face(img,roi,color,lo if mode==8 else hi)
            return (1,p) if p else (0,None)
        if mode in (6,7):
            window=C.TRAY_VIEW_WINDOWS[slot]
            roi=self.view_roi(img,window)
            if roi is None:
                return 2,None
            if mode==6:
                p=self.color_face(img,roi,color)
                return (1,p) if p else (0,None)
            if C.TRAY_EMPTY_LAB is None:
                return 2,None
            if self.materials.color_blobs(img,roi):
                return 0,None
            empty=img.find_blobs([C.TRAY_EMPTY_LAB],roi=roi,x_stride=1,y_stride=1,
                                 pixels_threshold=1,area_threshold=1,merge=False)
            coverage=sum(b.pixels() for b in empty)/float(roi[2]*roi[3])
            return (1,window[:2]) if coverage>=C.TRAY_EMPTY_FRACTION else (0,None)
        p=self.stations.blue_home(img)
        return (1,p) if p else (0,None)

    def observation_frame(self,img,now):
        session,request,mode,color,ring,slot=self.observation
        status,point=self.observed_point(img,now,mode,color,ring,slot)
        if status==1 and point is not None:
            if (self.obs_origin is None or
                    not near(point,self.obs_origin,C.STATION_JITTER_PX) or
                    (self.stable.last is not None and time.ticks_diff(now,self.stable.last)>C.MAX_FRAME_GAP_MS)):
                self.obs_origin=point
                self.obs_since=now
            stable=self.stable.update(point,now)
            hold=C.STILL_MS if mode==2 else C.OBS_STABLE_MS
            if stable is None or time.ticks_diff(now,self.obs_since)<hold:
                status=0
        else:
            self.obs_since=self.obs_origin=None
            self.stable.reset()
        if self.last_report is None or time.ticks_diff(now,self.last_report)>=C.OBS_REPORT_MS:
            u,v=point if status==1 else (0,0)
            self.link.send('OBSERVED',session,request,mode,status,int(u),int(v))
            self.last_report=now

    def frame(self, img, now):
        if self.state == 'OBSERVE':
            self.observation_frame(img,now)
        elif self.state == 'QR':
            self.qr_frame(img, now)
        elif self.state == 'RING':
            self.ring_frame(img, now)
        elif self.state == 'AREA':
            disk, _, _ = self.source.disk_sample(img)
            if disk:
                cx, cy, radius = [int(round(value)) for value in disk]
                self.link.finish('AREA_OK', cx, cy, radius)
                self.idle()
            elif self.due(now):
                self.link.send('LOST', 'AREA')
                self.last_report = now
        elif self.state == 'MATERIAL':
            self.material_frame(img, now)
        self.panel.update(self.board, self.state)


def run():
    if C.UART_PROTOCOL == 'V4':
        link_type, app_type = V4Link, ElectricalApp
    elif C.UART_PROTOCOL == 'V5':
        link_type, app_type = SerialLink, App
    else:
        raise ValueError('UART_PROTOCOL must be V4 or V5')
    print('FIRMWARE', os.uname())
    camera = Camera()
    camera.check()
    print('CSI/PIXEL PASS')
    panel = Panel()
    panel.check()
    print('LCD PASS' if C.LCD_ENABLED else 'LCD DISABLED')
    gc.collect()
    # Do not open UART or send READY before all startup checks pass.
    app = app_type(link_type(), panel)
    print('APP RUN', C.UART_PROTOCOL)
    frames = 0
    while True:
        app.commands(time.ticks_ms())
        img = camera.snapshot()
        app.frame(img, time.ticks_ms())
        frames += 1
        if frames % C.GC_EVERY_FRAMES == 0:
            gc.collect()


if __name__ == '__main__':
    run()
