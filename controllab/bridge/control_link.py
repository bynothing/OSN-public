"""ControlRuntime <-> existing OceanSim transport. No physics or 3D implementation.

Development CLI; the graphical research workbench is a separate U3 deliverable.
Record full numeric inputs/outputs/confirmations, never infer a physical commit
from a produced output or from connection loss.
"""
import argparse
import base64
import gzip
from collections import OrderedDict
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

sys.dont_write_bytecode = True

# #1803b：ControlLab 的版本写在包根目录的 controllab-release.json（打包时由 scripts/build-control-lab.ps1 写，和平台同一个版本号）。
# 握手里报这个版本，平台运行页和“官方演示”按它核对；读不到（开发目录里直接跑）时报空，平台显示“没有报版本”。
RELEASE_MANIFEST = 'controllab-release.json'


def package_version(installation=None):
    path = (installation or Path(__file__).resolve().parents[1]) / RELEASE_MANIFEST
    try:
        value = json.loads(path.read_text(encoding='utf-8-sig')).get('version')
        return value if isinstance(value, str) else ''
    except (OSError, ValueError, AttributeError):
        return ''


# How long to wait for the private runtime's reply. Per-period calls (compute, commit, ...) keep 5 s: the platform's own
# period budget is at most 2 s, so a reply after 5 s is a hung runtime. The first "configure" of a run is the runtime's
# one-time setup: it loads and verifies the algorithm plugin, and on a freshly built or freshly installed runtime it also
# pays the first start of the new binaries (antivirus scan of ControlRuntime.exe and oceansim_control.dll). Measured on
# the shared build machine right after a native build: 6.9 s and 20 s for the first two configures, then 70-80 ms. The
# platform does not time this setup (a run stays held until the program is ready), so 60 s only guards against a hang.
REPLY_TIMEOUT_S = 5
CONFIGURE_TIMEOUT_S = 60


class RuntimeClient:
    def __init__(self, exe, package):
        self.process = subprocess.Popen([str(exe), '--package', str(package)], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        self.replies = queue.Queue()
        def reader():
            for line in self.process.stdout:
                self.replies.put(line)
            self.replies.put(None)
        self.reader = threading.Thread(target=reader, daemon=True)
        self.reader.start()
        self.run = self.entity = None
        self.sequence = 0

    def call(self, op, request_id=None, *, reply_timeout=REPLY_TIMEOUT_S, **body):
        self.sequence += 1
        request = dict(schemaVersion=0, requestId=request_id or 'app-'+str(self.sequence),
                       op=op, runId=self.run, entityId=self.entity, **body)
        self.process.stdin.write(json.dumps(request, allow_nan=False, separators=(',', ':')).encode()+b'\n')
        self.process.stdin.flush()
        try: line = self.replies.get(timeout=reply_timeout)
        except queue.Empty:
            raise TimeoutError('Independent control runtime did not answer %s within %g s' % (op, reply_timeout)) from None
        if line is None: raise RuntimeError('Independent control runtime disconnected')
        response = json.loads(line)
        if response.get('requestId') != request['requestId']: raise RuntimeError('Runtime reply identity mismatch')
        if not response.get('ok'): raise RuntimeError(response.get('error'))
        return response['data']

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.close()
            try: self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill(); self.process.wait(timeout=5)
        self.reader.join(timeout=2)


def packed(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(',', ':'))


def open_log(path):
    """Optional lossless container; event bytes and line-flush semantics stay the same."""
    if path.suffix.lower()=='.gz':
        stream=gzip.open(path,'wt',encoding='utf-8',compresslevel=1)
        stream.reconfigure(line_buffering=True)
        return stream
    return path.open('w',encoding='utf-8',buffering=1)


def inline_frames(document, store):
    """S01 (ADR-0151 2.3): in an oceansim-imaging-frames/2 run a frame above 16 KiB carries only {"blob":{"bytes","sha256","index"}};
    its bytes arrive first on sensor.frames (linkfw 1.6 keeps them in link.blobs). Put them back as dataBase64 (the blob stays) so the
    algorithm, the display and the control log get the whole frame. Frames whose bytes did not arrive stay as references."""
    if store is None or not isinstance(document, dict):
        return document
    for frame in document.get('frames') or []:
        blob = frame.get('blob')
        if blob and 'dataBase64' not in frame:
            data = store.get(blob.get('sha256', ''))
            if data is not None:
                frame['dataBase64'] = base64.b64encode(data).decode('ascii')
    return document


def channel_session(own):
    sys.path.insert(0,str(Path(__file__).resolve().parent))
    from control_channels import ChannelSession
    return ChannelSession(own['table'], own['dictionary'], own['channels'], own.get('guidance'))


class ControlBridge:
    # W16 (D28): channel lists only. The original four-channel targets, guidance, missions and their reference policies are gone.
    def __init__(self, runtime, emit, own_config, own_channels, expected_run=None):
        self.expected_run = expected_run
        self.frames = None                                # S01: link.blobs (sensor.frames bytes) when the SDK has it
        self.notify_lifecycle = None
        self.first_target = None
        self.wait_for_target = False
        self.runtime, self.emit, self.own_config = runtime, emit, own_config
        if own_config is None or own_channels is None:
            raise ValueError('The control program runs its own channel PID algorithm with a channel list')
        self.channels = channel_session(own_channels)     # ADR-0118
        self.setup = None
        self.lost_input = None
        self.pending = None
        self.outputs = OrderedDict()
        self.commits = OrderedDict()
        self.last_committed = 0
        self.pending_frame = self.pending_result = self.pending_configuration = None
        self.before_compute = None
        self.stop_requested = lambda: False
        # R43（ADR-0145 2.7）：调灯。平台公告 world-requests.v1 时 lamps 是 world.result 里各盏灯现在的样子；
        # lamp_requests 是界面要的亮度（灯 → 0～1），随下一条 control.output 一起交（light.set）
        self.world_requests = False
        self.lamps = []
        self.lamp_requests = OrderedDict()

    def set_lamp(self, device, level, command_id):
        if not self.world_requests:
            raise ValueError('这次运行没有开调灯：运行配置的 externalControl.requests 要列 light.set')
        if not isinstance(device, str) or not any(lamp.get('id') == device for lamp in self.lamps):
            raise ValueError('没有这盏灯：%s' % device)
        if type(level) not in (int, float) or not 0.0 <= level <= 1.0:
            raise ValueError('亮度要在 0～1 之间')
        self.lamp_requests[device] = float(level)
        self.emit('lamp-requested', dict(commandId=command_id, device=device, level=float(level)))

    def take_lamp_requests(self):
        taken, self.lamp_requests = list(self.lamp_requests.items()), OrderedDict()
        return taken

    def world_result(self, body):
        """world.result（R44；R43 起带 lamps）：记下各盏灯，结果原样记进日志。"""
        result = json.loads(body.get('payloadJson') or '{}')
        if isinstance(result.get('lamps'), list):
            self.lamps = result['lamps']
        self.emit('world-result', dict(step=result.get('step'), results=result.get('results', []), lamps=self.lamps))

    def set_channels(self, value, command_id):
        if self.setup is None or self.pending:
            raise ValueError('Wait for physical confirmation before changing the algorithm reference')
        self.channels.adopt(value, command_id)
        if self.wait_for_target and self.first_target is None and self.notify_lifecycle is not None:
            self.first_target = command_id
            self.notify_lifecycle('ready', command_id)

    def set_guidance_reference(self, value, command_id):
        if self.setup is None or self.pending:
            raise ValueError('Wait for physical confirmation before changing the guidance reference')
        return self.channels.set_guidance_reference(value, command_id)

    def identity(self, packet):
        if packet.get('schemaVersion') != 1 or packet.get('runId') != self.runtime.run or packet.get('entityId') != self.runtime.entity:
            raise ValueError('Control packet version/run/entity mismatch')

    def configure(self, packet):
        if self.setup is not None:
            if self.setup != packet: raise ValueError('Setup changed during an active algorithm run')
            return
        if self.expected_run is not None and packet['runId'] != self.expected_run:
            raise ValueError('连接文件已过期，运行编号与平台不符，请重新读取当前连接。')
        self.runtime.run, self.runtime.entity = packet['runId'], packet['entityId']
        self.identity(packet)
        capabilities = packet.get('capabilities', [])
        self.world_requests = 'world-requests.v1' in capabilities      # R43：这次运行开了世界改变请求（调灯）
        context = json.loads(packet.get('physicalContextJson') or '{}')
        if 'adopted-reference.v1' not in capabilities or context.get('externalReferencePolicy') != 'channel-manual':
            raise ValueError('This platform run does not use a channel list; only the channel connection is supported')
        algorithm = self.own_config
        options = self.channels.prepare(packet, context, algorithm)
        result = self.runtime.call('configure', reply_timeout=CONFIGURE_TIMEOUT_S, control=algorithm, stepSeconds=packet['stepSeconds'],
            commandLimits=packet['commandLimits'], originDepthM=packet.get('originDepthM', 0), **options)
        try:
            self.channels.configured(result)
        except ValueError as error:      # tell the user which channel cannot be honoured; never switch it silently
            if self.channels.capability is not None:
                self.emit('channels-refused', dict(capability=self.channels.capability, blocked=self.channels.refused(), message=str(error)))
            raise
        self.setup = packet
        if self.notify_lifecycle is not None and 'control-lifecycle.v1' not in capabilities:
            self.wait_for_target = False
        self.emit('configured', dict(channels=self.channels.view(), setup=packet, result=result, algorithmSource='application'))

    def commit(self, packet):
        self.identity(packet)
        step = packet['committedStep']
        fingerprint = packed(packet)
        if step in self.commits:
            if self.commits[step] != fingerprint: raise ValueError('Conflicting duplicate physical confirmation')
            return
        source = packet.get('sourceStep', 0)
        if not self.pending and not self.outputs and step == source + 1 and step > 0:
            # A fresh binding receives the retained commit produced by the preceding controller.
            # Rebase only when a current input proves that this commit is its predecessor.
            return
        if not self.pending or self.pending != (source, packet['inputId']) or step != source+1:
            raise ValueError('Physical confirmation does not match a pending output')
        result = self.runtime.call('commit', request_id='commit-'+str(source), sourceStep=source,
                                   committedStep=step, actual=packet['actuatorActual'])
        self.pending = None
        self.last_committed = step
        self.commits[step] = fingerprint
        while len(self.commits)>128: self.commits.popitem(last=False)
        confirmed_input = {k: v for k, v in self.pending_frame.items() if k != 'sensors'}     # sensors are already in this step's computed event
        self.emit('committed', dict(confirmation=packet,result=result,
            algorithmInput=confirmed_input,configuration=self.pending_configuration))
        self.pending_frame = self.pending_result = self.pending_configuration = None

    def compute(self, packet, period):
        self.identity(packet)
        source = packet.get('sourceStep', 0)
        if period != source+1: raise ValueError('Control input clock/period mismatch')
        if source > 0 and not self.outputs and self.last_committed == 0:
            previous = packet.get('previousCommit') or {}
            self.identity(previous)
            if previous.get('committedStep') != source or previous.get('sourceStep', 0) + 1 != source:
                raise ValueError('Missing physical checkpoint for rejoining controller')
            self.channels.revision = max(self.channels.revision, previous.get('referenceRevision', 0) + 1)
            if not self.channels.command_id:
                import uuid
                self.channels.command_id = uuid.uuid4().hex
            self.runtime.call('rejoin', sourceStep=source)
            self.last_committed = source
            self.emit('rejoined', dict(runId=packet['runId'], sourceStep=source))
        key = packet['inputId']
        if key in self.outputs:
            old, output = self.outputs[key]
            if old != packed(packet): raise ValueError('Input identity reused with different body')
            self.emit('output-retry', dict(sourceStep=source,inputId=key))
            return output
        if self.pending:
            previous = packet.get('previousCommit')
            if previous is None: raise ValueError('Next input arrived before its physical confirmation')
            self.commit(previous)
        if self.before_compute is not None:
            self.before_compute()
        if self.stop_requested():
            raise ApplicationDisconnected()
        # The modelTruth field is for monitoring only. The algorithm gets the adopted inputs.
        position_source, attitude_source = packet['positionSource'], packet['attitudeSource']
        # ADR-0131: a formal run without an estimator has no pose at all (source unavailable, empty vectors)
        pose_source = 'external' if 'external' in (position_source,attitude_source) else 'estimation' if 'estimation' in (position_source,attitude_source) else 'truth' if 'truth' in (position_source,attitude_source) else 'unavailable'
        frame = dict(sourceStep=source,timeS=packet.get('timeS', 0),positionNedM=packet['positionNedM'],
            eulerRpyRad=packet['eulerRpyRad'],poseSource=pose_source,
            command=dict(force=packet['baseForce'],controlMask=packet.get('controlMask', 0),targets=packet['targets']),
            measurement=dict(sourceStep=packet.get('measurementStep', 0),values=packet['measured'],quality=packet['measurementQuality']),
            actualPrevious=packet['actuatorPrevious'])
        # ADR-0114 rev.1 / ADR-0130: the world's sensors delivered since the last confirmed input; /2 adds the sample index
        # (sample step, sequence, delivered step, status) and every configured device's status, passed through unchanged
        if packet.get('sensorSamplesJson'):
            frame['sensors'] = json.loads(packet['sensorSamplesJson'])
        lost = self.channels.lost(frame, packet)
        if lost is not None:             # compute nothing: the platform waits, and the user decides
            if self.lost_input != key:
                self.lost_input = key
                self.emit('feedback-lost', dict(sourceStep=source, inputId=key, timeS=packet.get('timeS', 0), channels=lost))
            return None
        self.lost_input = None
        if self.channels.guidance_reference is not None:
            frame['guidanceReference'] = json.loads(packed(self.channels.guidance_reference))
        result = self.runtime.call('compute',request_id='compute-'+str(source)+'-'+key,frame=frame)
        configuration = dict(result['configuration'])
        configuration['applicationReference'] = self.channels.record(dict(policy='channel-manual', runId=packet['runId'],
            entityId=packet['entityId'], sourceStep=source, inputId=key))
        output = dict(schemaVersion=1,runId=self.runtime.run,entityId=self.runtime.entity,sourceStep=source,inputId=key,
            force=result['force'],feedbackJson=packed(result['feedback']),configurationJson=packed(configuration),
            diagnosticCandidateJson=packed(result['diagnosticCandidate']))
        self.pending = (source,key)
        self.pending_frame,self.pending_result,self.pending_configuration=frame,result,configuration
        self.outputs[key] = (packed(packet),output)
        while len(self.outputs)>128: self.outputs.popitem(last=False)
        # S01 (ADR-0151 2.3): the control log and the display keep whole large frames (bytes from sensor.frames put back as dataBase64).
        # The runtime itself got the samples as sent (large frames as references): it does not read pictures and its stdio budget is 1 MiB.
        logged = frame if '"blob":' not in (packet.get('sensorSamplesJson') or '') else dict(frame, sensors=inline_frames(json.loads(packet['sensorSamplesJson']), self.frames))
        self.emit('computed',dict(**({} if not self.channels.held else dict(heldChannels=self.channels.held)),input=packet,algorithmInput=logged,referenceSource='application',output=output,runtime=result))
        return output

    def finish(self):
        if self.setup is not None:
            result = self.runtime.call('close')
            self.emit('algorithm-closed',dict(result=result,unconfirmedOutput=self.pending))


# Read-only sensor display (ADR-0114 proposal). A second link session that only subscribes (point=None): it never
# touches control.*, is never written to the control I/O log and never reaches ControlRuntime; losing it changes nothing
# in the control cycle. Frames are the host's own imaging frames (same bytes as the role port and the run journal).
DISPLAY_CHANNELS = ('sensor.imaging', 'sensor.depth', 'sensor.attitude', 'sensor.dvl', 'sensor.altimeter', 'sensor.usbl')
FRAMES_CHANNEL = 'sensor.frames'                     # S01: bytes of large frames; only offered in runs with an L2 frame device


class SensorDisplay:
    def __init__(self, linkfw, write, transport, host, port, interval=0.2):
        self.linkfw, self.write, self.interval = linkfw, write, interval
        self.target = dict(transport=transport, host=host, port=port)
        self.stopping = threading.Event()
        self.link = None
        self.thread = threading.Thread(target=self.run, daemon=True, name='sensor display')

    def start(self):
        self.thread.start()

    def stop(self):
        self.stopping.set()
        link = self.link
        if link is not None:
            try: link.close()
            except OSError: pass
        self.thread.join(timeout=2)

    def flush(self):
        """Send the latest frame per device and the latest readings gathered since the last flush (at most once per interval)."""
        while not self.stopping.wait(self.interval):
            with self.lock:
                if not self.dirty: continue
                body = dict(clock=self.clock, frames=list(self.frames.values()), readings=dict(self.readings))
                self.frames, self.dirty = {}, False
            self.write('display.sensors', body)

    def run(self):
        try:
            try:                                         # S01: also the frame bytes when the run offers them; an older run refuses the name
                self.link = self.linkfw.connect(name='oceansim-control-lab-display', point=None, subscribes=list(DISPLAY_CHANNELS) + [FRAMES_CHANNEL],
                                                version=package_version(), **self.target)
            except self.linkfw.Rejected as error:
                if error.reason != 'subscription-unknown': raise
                self.link = self.linkfw.connect(name='oceansim-control-lab-display', point=None, subscribes=list(DISPLAY_CHANNELS), version=package_version(), **self.target)
        except Exception as error:                       # the platform may not offer the channel (older host): say so, control goes on
            self.write('display.status', dict(connected=False, error=type(error).__name__ + ': ' + str(error)))
            return
        granted = sorted(name for name in self.link.channels if name in DISPLAY_CHANNELS)
        self.write('display.status', dict(connected=True, channels=granted, imaging='sensor.imaging' in granted))
        self.lock, self.frames, self.readings, self.dirty, self.clock = threading.Lock(), {}, {}, False, None
        flusher = threading.Thread(target=self.flush, daemon=True, name='sensor display flush')
        flusher.start()
        try:
            while not self.stopping.is_set():
                message = self.link.receive()
                if message is None: break
                channel, period, body = message
                if channel not in DISPLAY_CHANNELS: continue
                with self.lock:
                    if channel == 'sensor.imaging':
                        payload = json.loads(body.get('payloadJson') or '{}')
                        self.clock = payload.get('clock', self.clock)
                        inline_frames(payload, getattr(self.link, 'blobs', None))   # S01: sensor.frames came first
                        for frame in payload.get('frames', []):
                            if 'blob' in frame and 'dataBase64' not in frame: continue   # bytes lost (UDP): keep the previous picture
                            self.frames[frame['id']] = frame
                    else:
                        self.readings[body.get('sensor') or channel] = dict(body, channel=channel, period=period)
                    self.dirty = True
        except Exception as error:
            if not self.stopping.is_set():
                self.write('display.status', dict(connected=False, error=type(error).__name__ + ': ' + str(error)))
                self.stopping.set()
                return
        self.stopping.set()
        self.write('display.status', dict(connected=False, reason=self.link.bye or 'ended'))


class ApplicationDisconnected(Exception):
    pass


def answer(link, bridge, body, period):
    if bridge.wait_for_target and bridge.first_target is None: return
    output = bridge.compute(body, period)
    if output is not None:
        for device, level in bridge.take_lamp_requests():   # R43：调灯请求在这一周期的输出之前交，平台随这条输出收下
            link.set_lamp(device, level, period)
        link.publish('control.output', output, period)


def connect(linkfw, **options):
    """先连带请求通道的（world-requests，R43 调灯）；这次运行没开（接入点不在）时照旧只连 control-runtime-v1。"""
    if not hasattr(linkfw, 'REQUESTS_POINT'):                 # 1.4 以前的 SDK：没有请求通道
        return linkfw.connect(**options)
    try:
        return linkfw.connect(world_requests=True, **options)
    except linkfw.Rejected as error:
        if error.reason != 'point-unavailable' or not error.detail.startswith(linkfw.REQUESTS_POINT):
            raise
    return linkfw.connect(**options)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', type=Path, required=True)
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--sdk', type=Path, required=True, help='Directory containing existing linkfw.py')
    parser.add_argument('--transport', choices=('udp','tcp'), default='udp')
    parser.add_argument('--wait-for-target', action='store_true')
    parser.add_argument('--expected-run', help='Require the run identity from the local platform connection file')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=6101)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--config', type=Path, help='Algorithm JSON owned by this application; overrides compatibility metadata')
    parser.add_argument('--channels', type=Path, help='Application-owned channel list: {table, dictionary: exact texts, channels: active targets, optional guidance} (ADR-0118, W15)')
    parser.add_argument('--stdio', action='store_true', help='Application commands on stdin and structured monitoring events on stdout; no web service')
    parser.add_argument('--display-sensors', action='store_true', help='Also open a read-only subscription and send sensor display events (stdout only, never logged; ADR-0114 proposal)')
    args = parser.parse_args()
    if args.stdio:
        sys.stdout.reconfigure(encoding='utf-8',newline='\n',line_buffering=True)
        sys.stderr.reconfigure(encoding='utf-8')
    sys.path.insert(0,str(args.sdk.resolve()))
    import linkfw
    args.log.parent.mkdir(parents=True,exist_ok=True)
    own_config=None if args.config is None else json.loads(args.config.read_text(encoding='utf-8-sig'))
    own_channels=None if args.channels is None else json.loads(args.channels.read_text(encoding='utf-8-sig'))
    with open_log(args.log) as log:
        output_lock=threading.Lock()
        sequence=0
        def emit(kind, body):
            nonlocal sequence
            with output_lock:
                sequence+=1
                line=packed(dict(schemaVersion=1,eventSequence=sequence,kind=kind,recordedMonotonicS=time.monotonic(),body=body))+'\n'
                log.write(line)
                if args.stdio:
                    sys.stdout.write(line)
                    sys.stdout.flush()
        def display(kind, body):              # display-only events: stdout, no sequence number, not in the control log
            if not args.stdio: return
            with output_lock:
                sys.stdout.write(packed(dict(schemaVersion=1,kind=kind,recordedMonotonicS=time.monotonic(),body=body))+chr(10))
                sys.stdout.flush()
        sensors=None
        runtime = RuntimeClient(args.runtime.resolve(),args.package.resolve())
        bridge=None
        try:
            bridge = ControlBridge(runtime,emit,own_config,own_channels,args.expected_run)
            bridge.wait_for_target = args.wait_for_target
            emit('starting',dict(transport=args.transport,host=args.host,port=args.port,log=str(args.log.resolve()),threeDimensional=False))
            # ADR-0130：声明愿意接收 sensor-samples.v2（平台公告了才按 /2 发，否则照旧 /1；旧平台不认这一项时 SDK 去掉它再握手）
            # ADR-0133：声明 actuation-receipt.v1，物理回执带限幅后、“已限幅”和逐台明细（窗口按四栏显示）
            # #1803b：声明 observation-source.v1（认得正式运行的测量格式：没有真值、measured 带 measuredValid、回执没有艇体状态），
            # 并报本包的版本；平台见到没声明的程序就在运行页提示“可能是旧版本”
            # R43：运行开了世界改变请求时另绑 world-requests（声明 world-requests.v1），界面能调灯
            with connect(linkfw,name='oceansim-control-lab',point='control-runtime-v1',transport=args.transport,host=args.host,port=args.port,version=package_version(),
                         capabilities=['sensor-samples.v2','actuation-receipt.v1','observation-source.v1']) as link:
                emit('connected',dict(transport=args.transport,host=args.host,port=args.port,welcome=link.welcome))
                bridge.frames = getattr(link, 'blobs', None)    # S01: sensor.frames bytes collected by linkfw 1.6
                if args.display_sensors and args.stdio:
                    sensors=SensorDisplay(linkfw,display,args.transport,args.host,args.port);sensors.start()
                if args.stdio:
                    run_stdio(link,bridge,emit)
                    return
                waiting = []  # UDP may deliver the first latest frame before retained setup.
                while True:
                    message = link.receive()
                    if message is None: break
                    channel,period,body = message
                    if channel=='control.setup':
                        bridge.configure(body)
                        for saved_period,saved_body in waiting:
                            answer(link,bridge,saved_body,saved_period)
                        waiting.clear()
                    elif channel=='control.input':
                        if bridge.setup is None:
                            if len(waiting)>=8: raise ValueError('Too many control inputs before retained setup')
                            waiting.append((period,body))
                        else: answer(link,bridge,body,period)
                    elif channel=='control.commit' and bridge.setup is not None: bridge.commit(body)
                    elif channel=='world.result': bridge.world_result(body)
                emit('disconnected',dict(reason=link.bye))
        except Exception as e:
            emit('fault',dict(type=type(e).__name__,message=str(e)))
            raise
        finally:
            try:
                if sensors is not None: sensors.stop()
                if bridge is not None: bridge.finish()
            finally: runtime.close()


def run_stdio(link, bridge, emit):
    sys.path.insert(0,str(Path(__file__).resolve().parent))
    from command_session import CommandSession, read_commands
    stopping=threading.Event()
    messages=queue.Queue(maxsize=32)
    request = None
    last_send = 0
    def notify(action, command_id):
        nonlocal request, last_send
        request = dict(runId=bridge.runtime.run, session=link.welcome['session'], commandId=command_id, action=action)
        link.publish('control.lifecycle', request)
        last_send = time.monotonic()
    bridge.frames = getattr(link, 'blobs', None)        # S01: sensor.frames bytes collected by linkfw 1.6
    if 'control.lifecycle' in link.channels:
        bridge.notify_lifecycle = notify
    else:
        bridge.wait_for_target = False
    commands=CommandSession(bridge,emit,stopping)
    bridge.stop_requested=stopping.is_set
    reader=threading.Thread(target=read_commands,args=(sys.stdin.buffer,commands,emit,stopping),daemon=True)
    def receive():
        while not stopping.is_set():
            try: message=link.receive()
            except Exception as error: message=error
            while not stopping.is_set():
                try: messages.put(message,timeout=.1);break
                except queue.Full: pass
            if message is None or isinstance(message,Exception): return
    receiver=threading.Thread(target=receive,daemon=True)
    reader.start();receiver.start()
    waiting=[]
    last_ping=time.monotonic()
    platform_state = None
    try:
        while not stopping.is_set():
            commands.poll()
            if stopping.is_set(): break
            if request and time.monotonic() - last_send >= 0.5:
                if request['action'] == 'stop' or not bridge.outputs:
                    link.publish('control.lifecycle', request)
                last_send = time.monotonic()
            if time.monotonic()-last_ping>=2:
                link.ping();last_ping=time.monotonic()
            try: message=messages.get(timeout=.05)
            except queue.Empty: continue
            if message is None: break
            if isinstance(message,Exception): raise message
            channel,period,body=message
            if channel=='host.event':
                if body.get('kind') in ('waiting','connected','running','paused','disconnected','ended'):
                    if body.get('detail') != bridge.runtime.run or platform_state == body['kind']: continue
                    platform_state = body['kind']
                    emit('platform-state',dict(state=body['kind'],runId=body['detail']))
                continue
            if channel=='control.setup':
                bridge.configure(body)
                for saved_period,saved_body in waiting:
                    answer(link,bridge,saved_body,saved_period)
                waiting.clear()
            elif channel=='control.input':
                if bridge.setup is None:
                    if len(waiting)>=8: raise ValueError('Too many control inputs before retained setup')
                    waiting.append((period,body))
                else: answer(link,bridge,body,period)
            elif channel=='control.commit' and bridge.setup is not None: bridge.commit(body)
            elif channel=='world.result': bridge.world_result(body)
        emit('disconnected',dict(reason=link.bye or 'application-or-transport-ended',unconfirmedOutput=bridge.pending))
    except ApplicationDisconnected:
        emit('disconnected',dict(reason='application-request',unconfirmedOutput=bridge.pending))
    finally:
        stopping.set();commands.close();link.close();receiver.join(timeout=2);reader.join(timeout=2)


if __name__=='__main__': main()
