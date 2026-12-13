"""候选 Classic CAN v1 的主机编解码工具；协议尚待确认。

仅打印报文：python tools/can_host.py frames --node 1
无需 CAN 硬件的自检：python tools/can_host.py selftest
实际握手与监听：python tools/can_host.py demo --send --interface socketcan --channel can0
实际连接需要另外安装 python-can；示例只握手、发心跳和读遥测，不使能电机。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
import secrets
import struct
import sys
import time


def packet(opcode: int, session: int, sequence: int, epoch: int, payload: bytes = b"") -> bytes:
    size = 15 + len(payload)
    if size > 96:
        raise ValueError("逻辑包超过 96 字节")
    header = struct.pack("<BBBIII", opcode, size, 0, session, sequence, epoch)
    return header + payload


def fragments(raw: bytes, transfer: int) -> list[bytes]:
    return [bytes((transfer & 255, index)) + raw[offset:offset + 6]
            for index, offset in enumerate(range(0, len(raw), 6))]


def stop_frame() -> bytes:
    return b"STOP\x00"


def setpoint_payload(mode: int, target: float, *, id_a: float = 0.0,
                     feedforward_iq_a: float = 0.0, turns: int = 0) -> bytes:
    if not all(math.isfinite(value) for value in (target, id_a, feedforward_iq_a)):
        raise ValueError("目标必须是有限数值")
    if mode == 1:
        return struct.pack("<Bff", mode, id_a, target)
    if mode == 2:
        return struct.pack("<Bff", mode, target, feedforward_iq_a)
    if mode == 3 and 0 <= target < 2 * math.pi:
        return struct.pack("<Biff", mode, turns, target, feedforward_iq_a)
    raise ValueError("模式或圈内角无效")


def decode(raw: bytes) -> dict:
    if len(raw) < 15 or len(raw) > 96 or raw[1] != len(raw) or raw[2] != 0:
        raise ValueError("长度或保留字段错误")
    opcode, _, _, session, sequence, epoch = struct.unpack_from("<BBBIII", raw)
    result = {"opcode": opcode, "session": session, "sequence": sequence, "epoch": epoch}
    body = raw[15:]
    if opcode == 0x80:
        if body:
            raise ValueError("收到确认不携带载荷")
    elif opcode == 0x82:
        if len(body) != 8 or session == 0 or not any(body):
            raise ValueError("握手挑战字段错误")
        result["challenge"] = body
    elif opcode == 0x81:
        if len(body) != 40:
            raise ValueError("遥测长度错误")
        values = struct.unpack("<BBBBIIifffffI", body)
        keys = ("state", "mode", "voltage_source", "reserved", "faults", "applied_sequence",
                "turns", "angle_rad", "velocity_rad_s", "id_a", "iq_a", "bus_voltage", "encoder_age_us")
        result.update(zip(keys, values))
        if result["reserved"]:
            raise ValueError("遥测保留字段错误")
    else:
        result["payload"] = body
    return result


@dataclass
class Reassembler:
    transfer: int = -1
    index: int = 0
    started: float = 0.0
    size: int = 0
    data: bytearray = field(default_factory=bytearray)

    def feed(self, fragment: bytes, timestamp: float) -> dict | None:
        if not 3 <= len(fragment) <= 8:
            self.transfer = -1
            raise ValueError("CAN 帧长度错误")
        transfer, index = fragment[:2]
        if index == 0:
            if len(fragment) != 8 or not 15 <= fragment[3] <= 96:
                self.transfer = -1
                raise ValueError("首片长度错误")
            self.transfer, self.index, self.started, self.size = transfer, 0, timestamp, fragment[3]
            self.data.clear()
        if transfer != self.transfer or index != self.index or not 0 <= timestamp - self.started <= 0.020:
            self.transfer = -1
            raise ValueError("分片缺失、乱序或超时")
        remaining = self.size - len(self.data)
        if len(fragment) - 2 != min(6, remaining):
            self.transfer = -1
            raise ValueError("分片长度错误")
        self.data.extend(fragment[2:])
        self.index += 1
        if len(self.data) != self.size:
            return None
        self.transfer = -1
        return decode(bytes(self.data))


@dataclass
class Node:
    session: int = field(default_factory=lambda: secrets.randbits(32) or 1)
    sequence: int = 0
    epoch: int = 0
    hello_sequence: int = 0
    confirm_sequence: int = 0
    online: bool = False


class DemoHost:
    """单个 CAN 总线承载多个节点，收包按 ID 分发；不会自动 ARM。"""

    def __init__(self, bus, can_module, nodes: list[int]):
        if not nodes or len(nodes) != len(set(nodes)) or any(not 1 <= node <= 63 for node in nodes):
            raise ValueError("节点号必须唯一且位于 1～63")
        self.bus, self.can = bus, can_module
        self.nodes = {node: Node() for node in nodes}
        self.receivers: dict[int, Reassembler] = {}
        self.transfer = 0

    def send(self, node: int, opcode: int, body: bytes = b"", sequence: int | None = None) -> int:
        peer = self.nodes[node]
        if sequence is None:
            peer.sequence = (peer.sequence + 1) & 0xFFFFFFFF
            sequence = peer.sequence
        raw = packet(opcode, peer.session, sequence, peer.epoch, body)
        self.transfer = (self.transfer + 1) & 255
        for data in fragments(raw, self.transfer):
            self.bus.send(self.can.Message(arbitration_id=0x100 + node,
                                          is_extended_id=False, data=data), timeout=0.010)
        return sequence

    def send_setpoint(self, node: int, mode: int, target: float, **kwargs) -> int:
        if not self.nodes[node].online:
            raise RuntimeError("尚未建立会话")
        return self.send(node, 0x10, setpoint_payload(mode, target, **kwargs))

    def send_control(self, node: int, operation: int, mode: int = 0, valid_ms: int = 1000) -> int:
        if not self.nodes[node].online or not 0 <= operation <= 4 or not 1 <= valid_ms <= 5000:
            raise ValueError("会话或控制参数无效")
        if not 0 <= mode <= 3 or (operation != 1 and mode != 0):
            raise ValueError("控制操作的模式字段无效")
        return self.send(node, 0x20, struct.pack("<BBH", operation, mode, valid_ms))

    def receive(self, timeout: float = 0.02) -> tuple[int, dict] | None:
        message = self.bus.recv(timeout)
        if message is None or message.is_extended_id or message.is_remote_frame or message.is_fd:
            return None
        base = 0x280 if 0x281 <= message.arbitration_id <= 0x2BF else 0x200
        node = message.arbitration_id - base
        if node not in self.nodes:
            return None
        decoder = self.receivers.setdefault(message.arbitration_id, Reassembler())
        try:
            value = decoder.feed(bytes(message.data), time.monotonic())
        except ValueError:
            return None
        if value is None or value["opcode"] not in ((0x81,) if base == 0x280 else (0x80, 0x82)):
            return None
        peer = self.nodes[node]
        if value["session"] not in (0, peer.session):
            return None
        peer.epoch = value["epoch"]
        if value["session"] == peer.session:
            if value["opcode"] == 0x82 and value["sequence"] == peer.hello_sequence:
                peer.confirm_sequence = self.send(node, 2, value["challenge"])
            elif (value["opcode"] == 0x80 and peer.confirm_sequence != 0
                  and value["sequence"] == peer.confirm_sequence):
                peer.online = True
        return node, value

    def connect(self) -> None:
        for node, peer in self.nodes.items():
            peer.hello_sequence = self.send(node, 1)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.receive()
            if all(peer.online for peer in self.nodes.values()):
                return
        raise TimeoutError("部分节点未完成握手，请核对节点号、终端电阻和波特率")


def selftest() -> None:
    assert stop_frame() == bytes.fromhex("53 54 4F 50 00")
    assert len(packet(1, 7, 1, 0)) == 15
    assert decode(packet(3, 7, 2, 0))["payload"] == b""
    current = setpoint_payload(1, -0.25, id_a=0.5)
    assert current.hex() == "010000003f000080be"
    raw = packet(0x10, 0x12345678, 42, 7, current)
    assert len(raw) == 24 and raw[15:] == current
    assert raw[:15] == bytes.fromhex("10 18 00 78 56 34 12 2A 00 00 00 07 00 00 00")
    assert len(fragments(raw, 9)) == 4
    receiver = Reassembler()
    output = None
    for index, fragment in enumerate(fragments(raw, 9)):
        output = receiver.feed(fragment, index * 0.0002)
    assert output is not None and output["payload"] == current and output["sequence"] == 42
    challenge = struct.pack("<II", 0x10203040, 0x50607080)
    challenge_reply = packet(0x82, 7, 1, 2, challenge)
    assert len(challenge_reply) == 23 and len(fragments(challenge_reply, 2)) == 4
    assert decode(challenge_reply)["challenge"] == challenge
    reply = packet(0x80, 7, 2, 2)
    decoded = decode(reply)
    assert len(reply) == 15 and len(fragments(reply, 2)) == 3
    assert decoded == {"opcode": 0x80, "session": 7, "sequence": 2, "epoch": 2}
    invalid = (packet(0x80, 7, 2, 2, b"\x00"), packet(0x80, 7, 2, 2, bytes(16)),
               packet(0x80, 7, 2, 2, b"\x01"), packet(0x82, 7, 1, 2, challenge[:-1]),
               packet(0x82, 7, 1, 2, bytes(8)), packet(0x82, 0, 1, 2, challenge))
    for bad_reply in invalid:
        try:
            decode(bad_reply)
        except ValueError:
            pass
        else:
            raise AssertionError("非法应答或旧版应答格式未被拒绝")
    confirmed = packet(2, 7, 2, 2, challenge)
    assert len(confirmed) == 23 and len(fragments(confirmed, 2)) == 4
    assert decode(confirmed)["payload"] == challenge
    telemetry = struct.pack("<BBBBIIifffffI", 3, 1, 1, 0, 0, 42, -2, 1.0, 0.5, 0.0, 0.1, 12.0, 500)
    sample = decode(packet(0x81, 7, 100, 2, telemetry))
    assert sample["turns"] == -2 and sample["applied_sequence"] == 42 and sample["bus_voltage"] == 12.0
    bad = bytearray(raw)
    bad[2] = 1
    try:
        decode(bytes(bad))
    except ValueError:
        pass
    else:
        raise AssertionError("非零保留字段未被拒绝")
    try:
        decode(raw + b"\x00\x00")
    except ValueError:
        pass
    else:
        raise AssertionError("长度以外的额外尾部未被拒绝")
    selftest_handshake()
    print("Python 主机编解码及握手自检通过")


def selftest_handshake() -> None:
    """模拟 CAN 收发，验证独立挑战及 CONFIRM 收到确认；不访问实际适配器。"""
    from collections import deque
    from types import SimpleNamespace

    incoming, sent = deque(), []
    bus = SimpleNamespace(send=lambda message, timeout: sent.append(message),
                          recv=lambda timeout: incoming.popleft() if incoming else None)
    host = DemoHost(bus, SimpleNamespace(Message=SimpleNamespace), [2])
    peer = host.nodes[2]
    peer.session = 7
    peer.hello_sequence = host.send(2, 1)

    def deliver(opcode: int, sequence: int, body: bytes, session: int = 7) -> None:
        for data in fragments(packet(opcode, session, sequence, 3, body), 9):
            incoming.append(SimpleNamespace(arbitration_id=0x202, is_extended_id=False,
                                            is_remote_frame=False, is_fd=False, data=data))
            host.receive()

    deliver(0x80, 0, b"")
    assert not peer.online
    sent.clear()
    challenge = struct.pack("<II", 0x10203040, 0x50607080)
    deliver(0x82, peer.hello_sequence, challenge, session=8)
    assert not sent and not peer.online
    deliver(0x82, peer.hello_sequence, challenge)
    assert peer.confirm_sequence == 2 and peer.epoch == 3 and len(sent) == 4
    confirm = Reassembler()
    decoded = None
    for index, message in enumerate(sent):
        assert message.arbitration_id == 0x102
        decoded = confirm.feed(message.data, index * 0.0001)
    assert decoded is not None and decoded["opcode"] == 2 and decoded["payload"] == challenge
    # 旧版带状态字节的应答不能误建连。
    deliver(0x80, peer.confirm_sequence, b"\x01")
    assert not peer.online
    deliver(0x80, peer.confirm_sequence + 1, b"")
    assert not peer.online
    deliver(0x80, peer.confirm_sequence, b"")
    assert peer.online


def main() -> None:
    # 明确使用 UTF-8，Windows 下重定向帮助和测试输出时也保持中文可读。
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    if hasattr(sys.stderr, "reconfigure"):
        sys.stderr.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", nargs="?", default="frames", choices=("selftest", "frames", "demo"),
                        help="selftest=自检；frames=只打印；demo=握手与遥测示例")
    parser.add_argument("--send", action="store_true", help="明确允许 demo 连接硬件和发送握手/心跳")
    parser.add_argument("--node", type=int, default=1, help="打印报文所用节点号，默认 1")
    parser.add_argument("--nodes", default="1,2,3,4", help="实际总线节点号，以逗号分隔")
    parser.add_argument("--interface", default="socketcan", help="python-can 适配器类型，如 socketcan、pcan")
    parser.add_argument("--channel", default="can0", help="适配器通道名称")
    parser.add_argument("--seconds", type=float, default=10.0, help="demo 运行秒数")
    args = parser.parse_args()
    if args.action == "selftest":
        selftest()
    elif args.action == "frames":
        if not 1 <= args.node <= 63:
            parser.error("节点号范围为 1～63")
        for data in fragments(packet(1, 0x12345678, 1, 0), 1):
            print(f"{0x100 + args.node:03X}#{data.hex().upper()}")
        print(f"STOP: {0x080 + args.node:03X}#{stop_frame().hex().upper()}")
    else:
        if not args.send:
            parser.error("实际连接硬件需要显式添加 --send；只看报文请使用 frames")
        import can  # 实际连接时才需要 python-can。
        with can.Bus(interface=args.interface, channel=args.channel, bitrate=500000, fd=False) as bus:
            host = DemoHost(bus, can, [int(node) for node in args.nodes.split(",")])
            host.connect()
            deadline, heartbeat = time.monotonic() + args.seconds, 0.0
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= heartbeat:
                    for node in host.nodes:
                        host.send(node, 3)
                    heartbeat = now + 0.1
                received = host.receive()
                if received is not None and received[1]["opcode"] == 0x81:
                    print(received)


if __name__ == "__main__":
    main()
