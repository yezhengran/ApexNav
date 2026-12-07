"""Receive-only SocketCAN worker; no CAN transmit operation.

Interface validation uses a read-only RTM_GETLINK query to the local kernel,
so minimal ROS containers do not need an iproute2 installation.
"""
import select
import socket
import struct
import threading
import time

from .tracer_move_10cm import validate_interface

WIRE = struct.Struct('=IB3x8s')
IDS = (0x211, 0x221, 0x311)


def netlink_attributes(payload):
    result, offset = {}, 0
    while offset<len(payload):
        if len(payload)-offset<4:
            raise ValueError('Truncated interface attribute')
        length, kind = struct.unpack_from('=HH', payload, offset)
        if length<4 or offset+length>len(payload):
            raise ValueError('Invalid interface attribute size')
        result[kind & 0x3FFF] = payload[offset+4:offset+length]
        offset += (length+3)&~3
    return result


def interface_info():
    """Linux rtnetlink RTM_GETLINK only; never set flags, bitrate or mode."""
    index = socket.if_nametoindex('can0')
    body = struct.pack('=BBHiII', socket.AF_UNSPEC, 0, 0, index, 0, 0)
    request = struct.pack('=IHHII', 16+len(body), 18, 1, 1, 0)+body
    with socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, socket.NETLINK_ROUTE) as route:
        route.settimeout(2.)
        route.bind((0, 0))
        route.sendto(request, (0, 0))
        packet = route.recv(65535)
    length, kind, _, sequence, _ = struct.unpack_from('=IHHII', packet)
    if kind==2:
        code = struct.unpack_from('=i', packet, 16)[0]
        raise OSError(-code, 'Kernel rejected interface query')
    if kind!=16 or sequence!=1 or not 32<=length<=len(packet):
        raise ValueError('Unexpected kernel interface reply')
    _, _, hardware, actual_index, flags, _ = struct.unpack_from('=BBHiII', packet, 16)
    if hardware!=280 or actual_index!=index:  # ARPHRD_CAN
        raise ValueError('can0 is not the expected CAN interface')
    attributes = netlink_attributes(packet[32:length])
    link = netlink_attributes(attributes[18])  # IFLA_LINKINFO
    if link[1].rstrip(b'\0')!=b'can':
        raise ValueError('Wrong interface kind')
    data = netlink_attributes(link[2])
    bitrate = struct.unpack_from('=I', data[1])[0]
    state = struct.unpack_from('=I', data[4])[0]
    _, modes = struct.unpack_from('=II', data[5])
    return dict(ifname='can0', flags=['UP'] if flags & 1 else [], linkinfo=dict(
        info_kind='can', info_data=dict(state='ERROR-ACTIVE' if state==0 else 'NOT-ERROR-ACTIVE',
        bittiming=dict(bitrate=bitrate), ctrlmode=[name for bit, name in
            ((1, 'LOOPBACK'), (2, 'LISTEN-ONLY')) if modes & bit])))


class ReceiveOnlyOdometry:
    def __init__(self):
        # Interface inspection is also used by stdlib-only motion probes.
        from .sensor_geometry import WheelOdometry
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.error = None
        self.latest = {}
        self.odom = WheelOdometry()
        self.thread = threading.Thread(target=self._receive, daemon=True)

    def start(self):
        validate_interface(interface_info())
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join(timeout=2)

    def _receive(self):
        try:
            with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
                sock.setsockopt(socket.SOL_SOCKET, 35, 1)  # Linux 64-bit SO_TIMESTAMPNS_OLD
                # CAN_ERR_FLAG in a mask selects the error receive list; it must
                # not be included here. Errors have their own socket option below.
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                    b''.join(struct.pack('=II', ident, 0xC00007FF) for ident in IDS))
                # Python builds do not all export this Linux UAPI enum (raw.h: 2).
                sock.setsockopt(socket.SOL_CAN_RAW, getattr(socket, 'CAN_RAW_ERR_FILTER', 2),
                                struct.pack('=I', 0x1FFFFFFF))
                sock.bind(('can0',))
                while not self.stop.is_set():
                    if not select.select([sock], [], [], .02)[0]:
                        continue
                    packet, ancillary, flags, _ = sock.recvmsg(WIRE.size, 128)
                    if len(packet)!=WIRE.size or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                        raise ValueError('Truncated CAN feedback')
                    stamps = [struct.unpack('@ll', data[:16]) for level, kind, data in ancillary
                              if level==socket.SOL_SOCKET and kind==35 and len(data)>=16]
                    if len(stamps)!=1:
                        raise ValueError('Missing kernel CAN timestamp')
                    stamp = stamps[0][0]+stamps[0][1]/1e9
                    if not 0<=time.time()-stamp<=.10:
                        raise ValueError('Stale CAN receive queue or clock discontinuity')
                    ident, length, payload = WIRE.unpack(packet)
                    if ident & 0xE0000000 or length!=8 or ident not in IDS:
                        raise ValueError('CAN bus error or unsupported frame')
                    with self.lock:
                        if ident==0x211:
                            state, mode, voltage, errors, _, _ = struct.unpack('>BBHHBB', payload)
                            if state!=0 or mode not in (0, 1) or errors or not 225<=voltage<=300:
                                raise ValueError('Unhealthy chassis feedback')
                            self.latest[ident] = (stamp, (state, mode, voltage, errors))
                        elif ident==0x221:
                            values = struct.unpack('>hhhh', payload)
                            if abs(values[0])>300 or abs(values[1])>800 or values[2] or values[3]:
                                raise ValueError('Unexpected chassis velocity feedback')
                            self.latest[ident] = (stamp, values)
                        else:
                            wheels = list(struct.unpack('>ii', payload))
                            self.latest[ident] = (stamp, wheels)
                            angular = self.latest.get(0x221)
                            if angular is not None and 0<=stamp-angular[0]<=.25:
                                self.odom.update(stamp, wheels, angular[1][1]/1000.)
                                if len(self.odom.history)>2 and all(k in self.latest for k in IDS):
                                    self.ready.set()
        except Exception as exc:
            with self.lock:
                self.error = type(exc).__name__+': '+str(exc)
            self.ready.set()

    def sample(self, stamp=None):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            if not self.ready.is_set():
                raise LookupError('Waiting for wheel feedback history')
            if any(k not in self.latest or not 0<=time.time()-self.latest[k][0]<=.25 for k in IDS):
                raise RuntimeError('CAN feedback lost; restart the session')
            return self.odom.at(stamp) if stamp is not None else self.odom.history[-1]
