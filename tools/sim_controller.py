#!/usr/bin/env python3
"""
制御基板（USB プロトコル v3）と鰯を模擬する。実機なしで actuator_controller を試すためのもの.

    python3 sim_controller.py /tmp/sim_controller --iwashi 3:1 --iwashi 3:2:bdc --wall 7
    ros2 launch actuator_controller actuator_controller.launch.py port_name:=/tmp/sim_controller

標準入力：drive / ready / stop（非常停止スイッチ） / quit
モーターは指令どおりに理想的に動く（負荷・PID は模擬しない）。
"""
import argparse
import math
import os
import pty
import select
import struct
import sys
import time
import tty


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def toward(x, target, step):
    return target if abs(target - x) <= step else x + math.copysign(step, target - x)


class Joint:
    """ロボマス 1 台."""

    def __init__(self):
        self.enabled = False
        self.mode = 0
        self.pos = self.vel = self.value = self.vlim = 0.0
        self.offset = 0.0
        self.wall = -math.inf            # これより下へは動かない（突き当て）
        self.stamp = 0.0

    def step(self, dt, now):
        if self.mode in (1, 2) and now - self.stamp > 0.1:
            self.mode = 0 if self.mode == 1 else 4
        old = self.pos
        if self.mode == 2:
            self.pos = max(self.wall, self.pos + self.value * dt)
        elif self.mode == 3:
            self.pos = toward(self.pos, self.value, (self.vlim or 20.0) * dt)
        self.vel = (self.pos - old) / dt


class Traj:
    def __init__(self, tid, joints, start):
        self.id, self.joints, self.start = tid, joints, start
        self.points, self.last, self.state, self.end = [], False, 1, 0


class Iwashi:
    """鰯 1 枚（iwashi1 の Servo.c と同じ決まりで指令を受け付ける）."""

    REBOOT_IDS = range(0x02, 0x08)

    def __init__(self, brushed):
        self.brushed = brushed
        self.flash = {0x01: float(brushed), 0x02: 200.0, 0x03: -1.0, 0x04: 7.0, 0x05: 1000.0,
                      0x06: 1.0, 0x07: 1.0, 0x22: 500.0, 0x23: 5000.0, 0x40: 0.0, 0x41: 10.0,
                      0x42: 1.0, 0x50: 1.0, 0x51: 0.0}
        self.down = 0.0
        self.boot()

    def boot(self):
        self.ram, self.booted = dict(self.flash), dict(self.flash)
        self.mode = self.fault = 0
        self.pos = self.vel = self.value = 0.0
        self.origin, self.sys = True, None
        self.points, self.traj, self.last, self.t = [], 0, False, 0.0
        self.delay = self.end = 0.0
        self.stamp = self.home = 0.0

    def ready(self):
        return self.sys == 2 and not self.fault

    def set_sys(self, state):
        if state == 0 and self.sys:
            self.origin = False
        self.sys = state
        if state != 2:
            self.off()

    def off(self):
        self.mode = 0
        if self.traj in (1, 2):
            self.traj = 5

    def need_reboot(self):
        return any(self.ram[i] != self.booted[i] for i in self.REBOOT_IDS)

    def rx(self, func, d, now):
        """Return the reply of a setting request, or None."""
        if func == 0:
            mode, value = struct.unpack('<B3xf', d)
            self.stamp = now
            if mode == 0:
                self.fault = 0
                self.off()
            elif self.ready() and (mode not in (4, 7) or self.origin):
                if mode == 7:
                    self.points, self.traj, self.last, self.t = [], 1, False, 0.0
                    self.delay, self.end = value * 1e-3, 0.0
                else:
                    self.traj = 5 if self.traj in (1, 2) else 0
                if mode == 6 and self.mode != 6:
                    self.home = now
                self.mode, self.value = mode, value
        elif func == 2:
            pos, _, dt = struct.unpack('<fhH', d)
            self.end += (dt & 0x7FFF) * 1e-3
            if self.traj in (1, 2) and len(self.points) < 64:
                self.points.append((self.end, pos))
                self.last = bool(dt & 0x8000)
        elif func == 1:
            op, pid, _, _, value = struct.unpack('<BBBBf', d)
            result = 0
            if op == 1:
                self.ram[pid] = value
            elif op == 2:
                if self.mode:
                    result = 3
                else:
                    self.flash = dict(self.ram)
            elif op == 5:
                self.pos, self.origin = value, True
            out = 0.0 if op == 6 else self.ram.get(pid, 0.0)
            flags = int(self.need_reboot())
            if op == 4:
                self.boot()
                self.down = now + 1.5
            return struct.pack('<BBBBf', op, pid, result, flags, out)
        return None

    def step(self, dt, now):
        timeout = self.ram[0x40] * 1e-3
        if self.mode in (1, 2, 3) and timeout and now - self.stamp > timeout:
            self.off()
        old = self.pos
        if self.mode == 3:
            self.pos += self.value * 6.0 * dt
        elif self.mode == 4:
            self.pos = toward(self.pos, self.value, self.ram[0x22] * 6.0 * dt)
        elif self.mode == 6:
            if now - self.home < 0.5:
                self.pos += self.value * 6.0 * dt
            elif now - self.home > 1.0:          # 0.5 s 先に壁がある
                self.pos = old = self.value = self.ram[0x51]
                self.mode, self.origin = 4, True
        elif self.mode == 7:
            self.follow(dt)
        self.vel = (self.pos - old) / 6.0 / dt

    def follow(self, dt):
        if self.traj == 1:
            self.delay -= dt
            if self.delay > 0:
                return
            self.traj, self.prev = 2, (0.0, self.pos)
        else:
            self.t += dt
        while self.points and self.t >= self.points[0][0]:
            self.prev = self.points.pop(0)
        if not self.points:
            self.traj, self.mode = 3 if self.last else 4, 4
            self.pos = self.value = self.prev[1]
            return
        (t0, p0), (t1, p1) = self.prev, self.points[0]
        self.pos = p0 + (p1 - p0) * (self.t - t0) / (t1 - t0)

    def frames(self):
        fault = self.fault or {2: 0, 1: 5}.get(self.sys, 2)
        flags = (self.mode | (0 if self.origin else 8) | (16 if self.ready() else 0) |
                 (64 if self.need_reboot() else 0) | (128 if self.fault else 0))
        yield 0x8, struct.pack('<ff', self.pos, self.vel)
        yield 0x9, struct.pack('<fHBB', 0.0, 2400, flags, fault)
        if self.traj:
            yield 0xB, struct.pack('<BBBBI', self.traj, len(self.points), 0, 0, int(self.t * 1e3))


class Controller:
    def __init__(self, fd, iwashi):
        self.fd, self.iwashi = fd, iwashi
        self.buf = b''
        self.joints = [Joint() for _ in range(16)]
        self.trajs = []
        self.switch, self.ems, self.host_stop = True, False, False
        self.host_ms = -1e9
        self.sys = 0

    def send(self, kind, payload):
        body = struct.pack('<BH', kind, len(payload)) + payload
        try:
            os.write(self.fd, b'\xA5\x5A' + body + struct.pack('<H', crc16(body)))
        except (BlockingIOError, OSError):
            pass

    def receive(self, now):
        try:
            self.buf += os.read(self.fd, 65536)
        except (BlockingIOError, OSError):
            return
        while len(self.buf) >= 7:
            if self.buf[:2] != b'\xA5\x5A':
                self.buf = self.buf[1:]
                continue
            kind, n = struct.unpack_from('<BH', self.buf, 2)
            if len(self.buf) < n + 7:
                return
            body, crc = self.buf[2:5 + n], struct.unpack_from('<H', self.buf, 5 + n)[0]
            self.buf = self.buf[7 + n:]
            if crc16(body) == crc:
                self.host_ms = now
                self.dispatch(kind, body[3:], now)

    def release(self, joint):
        for t in self.trajs:
            if joint in t.joints:
                t.joints.remove(joint)

    def dispatch(self, kind, p, now):
        if kind == 0x02:
            j, flags = p[0], p[1]
            offset = struct.unpack_from('<d', p, 8)[0]
            joint = self.joints[j]
            joint.enabled = bool(flags & 1)
            joint.pos += offset - joint.offset
            joint.wall += offset - joint.offset
            joint.offset = offset
        elif kind == 0x04:
            for k in range(p[0]):
                j, mode, vlim, value = struct.unpack_from('<BBHf', p, 4 + 8 * k)
                if self.sys != 2:
                    self.send(0x86, struct.pack('<BBH', kind, 1, j))
                    continue
                joint = self.joints[j]
                joint.mode, joint.value, joint.stamp = mode, value, now
                joint.vlim = vlim * 1e-3
        elif kind == 0x05:
            tid, flags, nj, delay, n = struct.unpack_from('<HBBHB', p)
            names = list(p[8:8 + nj])
            if flags & 1:
                for j in names:
                    self.release(j)
                    self.joints[j].mode = 4
                self.trajs = self.trajs[-3:] + [Traj(tid, names, now + delay * 1e-3)]
            traj = next(t for t in self.trajs if t.id == tid)
            for k in range(n):
                o = 8 + nj + k * (4 + 12 * nj)
                t_us = struct.unpack_from('<I', p, o)[0]
                pos = [struct.unpack_from('<d', p, o + 4 + 12 * i)[0] for i in range(nj)]
                traj.points.append((t_us, pos))
                traj.end = t_us
            traj.last = bool(flags & 2)
        elif kind == 0x06:
            for t in self.trajs:
                if t.id == struct.unpack('<H', p)[0] and t.state in (1, 2):
                    t.state = 5
        elif kind == 0x07:
            for k in range(p[0]):
                j, mode = p[4 + 2 * k], p[5 + 2 * k]
                self.release(j)
                self.joints[j].mode = mode if self.sys == 2 else 0
        elif kind == 0x08:
            self.host_stop = bool(p[0])
        elif kind == 0x09:
            bus, _, _, _, cid = struct.unpack_from('<BBBBI', p)
            board = self.iwashi.get((bus, (cid & 15) + 1))
            if board and 0x300 <= cid < 0x330 and now >= board.down:
                reply = board.rx((cid >> 4) & 15, p[8:16], now)
                if reply:
                    self.can_frame(bus, 0x3A0 | (cid & 15), reply)

    def can_frame(self, bus, cid, data):
        self.send(0x85, struct.pack('<BBBBI', bus, 0, 8, 0, cid) + data + bytes(4))

    def step(self, dt, now):
        ok = not self.ems and not self.host_stop and now - self.host_ms < 0.5
        self.sys = 0 if not ok else 2 if self.switch else 1
        for j in self.joints:
            if self.sys != 2:
                j.mode = 0
            j.step(dt, now)
        for t in self.trajs:
            if t.state in (1, 2) and self.sys != 2:
                t.state = 6
            if t.state not in (1, 2) or now < t.start:
                continue
            t.state = 2
            while t.points and (now - t.start) * 1e6 >= t.points[0][0]:
                for j, pos in zip(t.joints, t.points.pop(0)[1]):
                    self.joints[j].pos = pos
            if not t.points:
                t.state = 3 if t.last else 4
        for b in self.iwashi.values():
            if now < b.down:
                continue
            if b.sys != self.sys:
                b.set_sys(self.sys)
            b.step(dt, now)

    def telemetry(self, now):
        used = [(i, j) for i, j in enumerate(self.joints) if j.enabled]
        mask = sum(1 << i for i, _ in used)
        flags = ((1 if self.sys == 2 else 0) | (2 if self.switch else 0) | (4 if self.ems else 0) |
                 (8 if self.host_stop else 0))
        p = struct.pack('<IBBHHHBBH', int(now * 1e3) & 0xFFFFFFFF, self.sys, flags, mask, 0, mask,
                        len(used), 3, 0)
        for i, j in used:
            p += struct.pack('<BBBBdffdff', i, j.mode, 0, 30, j.pos, j.vel, 0, j.pos, j.vel, 0)
        self.send(0x81, p)
        p = b''
        for t in self.trajs:
            run = int(max(0.0, now - t.start) * 1e6)
            p += struct.pack('<HBBBBHII', t.id, t.state, len(t.points), 64 - len(t.points),
                             len(t.joints), 0, run, t.end)
        self.send(0x82, p.ljust(64, b'\0'))
        for (bus, number), b in self.iwashi.items():
            if now >= b.down:
                for func, data in b.frames():
                    self.can_frame(bus, 0x300 | func << 4 | (number - 1), data)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('link', help='仮想シリアルポートの名前（シンボリックリンクを作る）')
    ap.add_argument('--iwashi', action='append', default=[], metavar='BUS:BOARD[:bdc]')
    ap.add_argument('--wall', action='append', default=[], type=int, metavar='K',
                    help='robomasK の 0.3 rad 下に突き当てを置く')
    args = ap.parse_args()
    iwashi = {}
    for text in args.iwashi:
        f = text.split(':')
        iwashi[(int(f[0]), int(f[1]))] = Iwashi(f[2:] == ['bdc'])

    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    if os.path.islink(args.link):
        os.remove(args.link)
    os.symlink(os.ttyname(slave), args.link)
    print(f'{args.link} -> {os.ttyname(slave)}', flush=True)

    sim = Controller(master, iwashi)
    for k in args.wall:
        sim.joints[k - 1].wall = -0.3
    inputs = [master, sys.stdin]
    last = sent = time.monotonic()
    try:
        while True:
            for f in select.select(inputs, [], [], 0.002)[0]:
                if f is not sys.stdin:
                    continue
                word = sys.stdin.readline()
                if not word:
                    inputs.remove(sys.stdin)
                elif word.strip() in ('drive', 'ready', 'stop'):
                    sim.ems = word.strip() == 'stop'
                    sim.switch = word.strip() == 'drive'
                elif word.strip() == 'quit':
                    return
            now = time.monotonic()
            sim.receive(now)
            if now > last:
                sim.step(now - last, now)
                last = now
            if now - sent >= 0.01:
                sent = now
                sim.telemetry(now)
    except KeyboardInterrupt:
        pass
    finally:
        os.remove(args.link)


if __name__ == '__main__':
    main()
