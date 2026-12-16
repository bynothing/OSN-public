"""Bounded application commands. Only poll() calls the algorithm runtime."""
from collections import OrderedDict
import hashlib
import json
import os
import queue
import re


def canonical(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, separators=(',', ':'))


class CommandSession:
    def __init__(self, bridge, emit, stopping):
        self.bridge, self.emit, self.stopping = bridge, emit, stopping
        self.incoming = queue.Queue(maxsize=64)
        self.cache = OrderedDict()
        self.deferred = []
        bridge.before_compute = self.poll

    def submit(self, request):
        self.incoming.put_nowait(request)

    def reply(self, command_id, **body):
        result = dict(commandId=command_id, **body)
        if command_id in self.cache:
            self.cache[command_id][1] = result
        self.emit('command-result', result)

    def poll(self):
        for _ in range(64):
            try:
                request = self.incoming.get_nowait()
            except queue.Empty:
                break
            command_id = request.get('commandId') if isinstance(request, dict) else None
            try:
                if not isinstance(command_id, str) or not re.fullmatch('[0-9a-f]{32}', command_id):
                    raise ValueError('commandId must be 32 lowercase hexadecimal characters')
                fingerprint = hashlib.sha256(canonical(request).encode()).hexdigest()
                if command_id in self.cache:
                    old, result = self.cache[command_id]
                    if old != fingerprint:
                        # Do not overwrite the result of the original accepted operation.
                        self.emit('command-rejected', dict(commandId=command_id, error='Command identity reused with different body'))
                    elif result is not None:
                        self.emit('command-result', result)
                    else:
                        self.emit('command-waiting', dict(commandId=command_id, reason='awaiting-physical-boundary'))
                    continue
                while len(self.cache) >= 256:
                    completed = next((key for key, value in self.cache.items() if value[1] is not None), None)
                    if completed is None:
                        raise ValueError('Command history budget exhausted')
                    del self.cache[completed]
                self.cache[command_id] = [fingerprint, None]
                if type(request.get('schemaVersion')) is not int or request['schemaVersion'] != 1:
                    raise ValueError('Unsupported application command schema')
                op = request.get('op')
                if op == 'disconnect':
                    self.stopping.set()
                    self.reply(command_id, ok=True, state='disconnecting', unconfirmedOutput=self.bridge.pending)
                elif op in ('status', 'parameters.get', 'run.stop', 'lamps.set'):
                    self.execute(request)
                elif op in ('channels.set', 'guidance.reference.set', 'parameters.submit', 'parameters.cancel'):
                    if self.bridge.setup is None or self.bridge.pending:
                        if len(self.deferred) >= 64:
                            raise ValueError('Deferred command budget exhausted')
                        self.deferred.append(request)
                        self.emit('command-waiting', dict(commandId=command_id, reason='awaiting-physical-boundary'))
                    else:
                        self.execute(request)
                else:
                    raise ValueError('Unknown application operation')
            except Exception as error:
                self.reply(command_id if isinstance(command_id, str) else None, ok=False, error=str(error)[:2000])
        if self.bridge.setup is not None and not self.bridge.pending and not self.stopping.is_set():
            deferred, self.deferred = self.deferred, []
            for request in deferred:
                self.execute(request)

    def execute(self, request):
        command_id, op = request['commandId'], request['op']
        try:
            if self.stopping.is_set():
                raise ValueError('Application is disconnecting')
            if request.get('runId') != self.bridge.runtime.run:
                raise ValueError('Application command run mismatch; refresh the active run')
            if op == 'status':
                self.reply(command_id, ok=True, runId=self.bridge.runtime.run, entityId=self.bridge.runtime.entity,
                    configured=self.bridge.setup is not None, committedStep=self.bridge.last_committed,
                    physicalConfirmationPending=self.bridge.pending is not None, reference=self.bridge.reference)
                return
            if self.bridge.setup is None:
                raise ValueError('No configured algorithm run')
            if op == 'run.stop':
                if self.bridge.notify_lifecycle is None:
                    raise ValueError('当前平台未提供外部停止接口。')
                self.bridge.notify_lifecycle('stop', command_id)
                self.reply(command_id, ok=True, state='stop-requested')
            elif op == 'lamps.set':                            # R43：调灯，随下一条控制输出交 light.set
                lamp = request.get('request') if isinstance(request.get('request'), dict) else {}
                self.bridge.set_lamp(lamp.get('device'), lamp.get('level'), command_id)
                self.reply(command_id, ok=True, state='queued', device=lamp['device'], level=float(lamp['level']))
            elif op == 'channels.set':
                self.bridge.set_channels(request['channels'], command_id)
                self.reply(command_id, ok=True, state='accepted', acceptedAtStep=self.bridge.last_committed, channels=self.bridge.channels.view())
            elif op == 'guidance.reference.set':
                accepted = self.bridge.set_guidance_reference(request['reference'], command_id)
                self.reply(command_id, ok=True, state='accepted', acceptedAtStep=self.bridge.last_committed, guidanceReference=accepted)
            elif op == 'parameters.get':
                result = self.bridge.runtime.call('parameters')
                self.reply(command_id, ok=True, state='algorithm-state', physicalConfirmationPending=self.bridge.pending is not None, result=result)
            else:
                value = json.loads(canonical(request['request']))
                if op == 'parameters.submit':
                    value.setdefault('eventId', command_id)
                    value.setdefault('notBeforeStep', self.bridge.last_committed+1)
                result = self.bridge.runtime.call(op, request=value)
                self.reply(command_id, ok=True, state='algorithm-receipt', result=result)
        except Exception as error:
            self.reply(command_id, ok=False, error=str(error)[:2000])

    def close(self):
        for request in self.deferred:
            self.reply(request['commandId'], ok=False, error='Disconnected before physical boundary; command not submitted')
        self.deferred.clear()


def command_lines(stream, stopping):
    """Cancellable pipe reads; never leave a daemon inside BufferedReader at shutdown."""
    try: descriptor=stream.fileno()
    except (AttributeError,OSError,ValueError): descriptor=None
    if descriptor is None:
        while not stopping.is_set():
            line=stream.readline(65538)
            if not line:return
            if len(line)>65536:
                while line and not line.endswith(b'\n'):line=stream.readline(65538)
                yield b' '*65537+b'\n'
            else:yield line
        return
    if os.name=='nt':
        import ctypes
        import msvcrt
        from ctypes import wintypes
        peek=ctypes.WinDLL('kernel32',use_last_error=True).PeekNamedPipe
        peek.argtypes=[wintypes.HANDLE,ctypes.c_void_p,wintypes.DWORD,ctypes.c_void_p,ctypes.POINTER(wintypes.DWORD),ctypes.c_void_p]
        peek.restype=wintypes.BOOL
        handle=msvcrt.get_osfhandle(descriptor)
    buffer=bytearray();discarding=False
    while not stopping.is_set():
        if os.name=='nt':
            available=wintypes.DWORD()
            if not peek(handle,None,0,None,ctypes.byref(available),None):
                error=ctypes.get_last_error()
                if error in (109,232):break
                raise OSError(error,'Application command input must be an open pipe')
            if not available.value:stopping.wait(.02);continue
            chunk=os.read(descriptor,min(available.value,4096))
        else:
            import select
            if not select.select([descriptor],[],[],.02)[0]:continue
            chunk=os.read(descriptor,4096)
        if not chunk:break
        for byte in chunk:
            if byte==10:
                yield b' '*65537+b'\n' if discarding else bytes(buffer)+b'\n'
                buffer.clear();discarding=False
            elif len(buffer)<65537:buffer.append(byte)
            else:discarding=True
    if buffer and not stopping.is_set():yield b' '*65537+b'\n' if discarding else bytes(buffer)


def read_commands(stream, commands, emit, stopping):
    try:
        for line in command_lines(stream,stopping):
            try:
                if len(line) > 65536:
                    raise ValueError('Application command exceeds 64KiB line budget')
                request = json.loads(line.decode('utf-8'), parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Nonfinite JSON')))
                commands.submit(request)
            except Exception as error:
                emit('command-rejected', dict(error='Application command queue is full' if isinstance(error,queue.Full) else str(error)[:2000]))
    except Exception as error:
        emit('command-input-fault',dict(error=str(error)[:2000]))
    finally:stopping.set()
