"""Local Unix-socket Motion API; ROS topics are never authorization credentials."""
import json
import os
from pathlib import Path
import socket
import socketserver
import stat
import struct
import threading

from .general_motion import MotionRejected

MAX_REQUEST = 8192


class _Server(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True
    allow_reuse_address = False


class MotionApiServer:
    def __init__(self, path, controller):
        self.path = Path(path)
        self.controller = controller
        self.server = None
        self.thread = None
        self.inode = None

    def start(self):
        parent = self.path.parent
        if not parent.is_dir() or parent.stat().st_uid != os.geteuid() or parent.stat().st_mode & 0o077:
            raise RuntimeError('MOTION_SOCKET_DIRECTORY_MUST_BE_PRIVATE_AND_OWNED')
        if self.path.exists() or self.path.is_symlink():
            raise RuntimeError('MOTION_SOCKET_PATH_ALREADY_EXISTS')
        if not hasattr(socket, 'SO_PEERCRED'):
            raise RuntimeError('PEER_CREDENTIALS_REQUIRED')
        controller = self.controller
        uid = os.geteuid()

        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                try:
                    _, peer_uid, _ = struct.unpack('3i', self.request.getsockopt(
                        socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize('3i')))
                    if peer_uid != uid:
                        raise MotionRejected('LOCAL_OPERATOR_UID_REQUIRED')
                    self.request.settimeout(2)
                    raw = self.rfile.readline(MAX_REQUEST + 1)
                    if not raw.endswith(b'\n') or len(raw) > MAX_REQUEST:
                        raise MotionRejected('INVALID_REQUEST_SIZE')
                    request = json.loads(raw)
                    if not isinstance(request, dict) or request.get('version') != 1:
                        raise MotionRejected('MOTION_API_VERSION_REQUIRED')
                    operation = request.get('operation')
                    if operation == 'authorize':
                        result = controller.authorize(request.get('reference'),
                                                      request.get('confirmation'), request.get('ttl_s'))
                    elif operation == 'move':
                        result = controller.move(request.get('token'), request.get('targets'),
                                                 request.get('duration_s'))
                    elif operation == 'status':
                        result = controller.status(request.get('command_id'))
                    elif operation == 'revoke':
                        result = controller.revoke(request.get('token'))
                    elif operation == 'stop':
                        result = controller.stop()
                    else:
                        raise MotionRejected('UNKNOWN_MOTION_OPERATION')
                    response = dict(ok=True, result=result)
                except Exception as exc:
                    response = dict(ok=False, error=str(exc) if isinstance(
                        exc, (MotionRejected, ValueError)) else type(exc).__name__)
                self.wfile.write((json.dumps(response, allow_nan=False) + '\n').encode())

        previous = os.umask(0o077)
        try:
            self.server = _Server(str(self.path), Handler)
            os.chmod(self.path, 0o600)
        finally:
            os.umask(previous)
        if not stat.S_ISSOCK(self.path.stat().st_mode):
            raise RuntimeError('MOTION_SOCKET_NOT_SOCKET')
        self.inode = self.path.stat().st_ino
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       name='manual_motion_api', daemon=True)
        self.thread.start()

    def close(self):
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()
        if self.path.exists() and self.path.stat().st_ino == self.inode:
            self.path.unlink()


def request(path, operation, **payload):
    message = json.dumps(dict(version=1, operation=operation, **payload), allow_nan=False).encode() + b'\n'
    if len(message) > MAX_REQUEST:
        raise MotionRejected('REQUEST_TOO_LARGE')
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(5)
        connection.connect(str(path))
        connection.sendall(message)
        data = bytearray()
        while not data.endswith(b'\n'):
            chunk = connection.recv(4096)
            if not chunk or len(data) + len(chunk) > 65536:
                raise MotionRejected('INVALID_MOTION_RESPONSE')
            data.extend(chunk)
    response = json.loads(data)
    if not response.get('ok'):
        raise MotionRejected(response.get('error', 'MOTION_REQUEST_FAILED'))
    return response['result']
