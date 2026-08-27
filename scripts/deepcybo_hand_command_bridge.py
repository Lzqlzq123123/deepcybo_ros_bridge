#!/usr/bin/env python3
"""Publish solved DeepCybo Wuji hand commands from TCP to ROS JointState.

This controller-side bridge intentionally performs no Manus subscription,
coordinate conversion, retargeting, filtering, or direct hardware control.
DeepCybo's StreamingIK/WujiHandIK is the sole hand solver.
"""

from __future__ import annotations

import argparse
import math
import socket
import struct
import threading
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


COMMAND_MAGIC = b"DCH1"
COMMAND_VERSION = 1
COMMAND_DIM = 20
COMMAND_PAYLOAD_BYTES = COMMAND_DIM * 4
COMMAND_FRAME = struct.Struct(f"<4sIQQII{COMMAND_DIM}f")
COMMAND_FRAME_BYTES = COMMAND_FRAME.size
SIDES = {0: "left", 1: "right"}
DEFAULT_LEFT_TOPIC = "/primeu/control/human/raw/left_hand_commands"
DEFAULT_RIGHT_TOPIC = "/primeu/control/human/raw/right_hand_commands"


@dataclass(frozen=True)
class CommandFrame:
    sequence: int
    source_timestamp_ns: int
    side: str
    qpos: tuple[float, ...]


def unpack_command_frame(raw: bytes) -> CommandFrame:
    if len(raw) != COMMAND_FRAME_BYTES:
        raise ValueError(
            f"command frame must have {COMMAND_FRAME_BYTES} bytes, got {len(raw)}"
        )
    magic, version, sequence, timestamp_ns, payload_bytes, side_id, *qpos = (
        COMMAND_FRAME.unpack(raw)
    )
    if magic != COMMAND_MAGIC:
        raise ValueError("invalid command frame magic")
    if version != COMMAND_VERSION:
        raise ValueError(f"unsupported command frame version: {version}")
    if payload_bytes != COMMAND_PAYLOAD_BYTES:
        raise ValueError(f"invalid command payload length: {payload_bytes}")
    if side_id not in SIDES:
        raise ValueError(f"invalid command side: {side_id}")
    if timestamp_ns <= 0:
        raise ValueError("command source timestamp must be positive")
    if not all(math.isfinite(value) for value in qpos):
        raise ValueError("command qpos contains a non-finite value")
    return CommandFrame(sequence, timestamp_ns, SIDES[side_id], tuple(qpos))


class CommandFrameDecoder:
    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, chunk: bytes) -> list[CommandFrame]:
        self._buffer.extend(chunk)
        frames = []
        try:
            while self._buffer:
                if len(self._buffer) >= 4 and self._buffer[:4] != COMMAND_MAGIC:
                    raise ValueError("invalid TCP command stream magic")
                if len(self._buffer) < COMMAND_FRAME_BYTES:
                    break
                raw = bytes(self._buffer[:COMMAND_FRAME_BYTES])
                del self._buffer[:COMMAND_FRAME_BYTES]
                frames.append(unpack_command_frame(raw))
        except Exception:
            self._buffer.clear()
            raise
        return frames


class WujiCommandBridge(Node):
    def __init__(
        self,
        host: str,
        port: int,
        stale_timeout_sec: float,
    ) -> None:
        super().__init__("deepcybo_wuji_command_bridge")
        if not host:
            raise ValueError("TCP listen host must not be empty")
        if not 1 <= port <= 65535:
            raise ValueError("TCP listen port must be in 1..65535")
        if not math.isfinite(stale_timeout_sec) or stale_timeout_sec <= 0.0:
            raise ValueError("stale timeout must be finite and positive")

        self._stale_timeout_sec = stale_timeout_sec
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._pending: dict[str, tuple[CommandFrame, float]] = {}
        self._last_received = {"left": None, "right": None}
        self._stale_reported = {"left": False, "right": False}
        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((host, port))
        self._server.listen(1)
        self._server.settimeout(0.25)
        self._connection: socket.socket | None = None

        self._publishers = {
            "left": self.create_publisher(
                JointState,
                DEFAULT_LEFT_TOPIC,
                10,
            ),
            "right": self.create_publisher(
                JointState,
                DEFAULT_RIGHT_TOPIC,
                10,
            ),
        }
        self._joint_names = {
            side: [
                f"{side}_finger{finger}_joint{joint}"
                for finger in range(1, 6)
                for joint in range(1, 5)
            ]
            for side in ("left", "right")
        }
        self._timer = self.create_timer(0.002, self._publish_pending)
        self._thread = threading.Thread(
            target=self._receive_loop,
            name="deepcybo-hand-command-tcp",
            daemon=True,
        )
        self._thread.start()
        self.get_logger().info(
            f"listening for solved DeepCybo hand commands on {host}:{port}; "
            f"left={DEFAULT_LEFT_TOPIC}, right={DEFAULT_RIGHT_TOPIC}"
        )

    def _clear_connection_state(self) -> None:
        with self._lock:
            self._pending.clear()
            self._last_received = {"left": None, "right": None}
            self._stale_reported = {"left": False, "right": False}

    def _receive_connection(self, connection: socket.socket) -> None:
        decoder = CommandFrameDecoder()
        latest_sequence: dict[str, int] = {}
        connection.settimeout(0.25)
        while not self._closed.is_set():
            try:
                chunk = connection.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("DeepCybo hand command client disconnected")
            for frame in decoder.feed(chunk):
                previous = latest_sequence.get(frame.side)
                if previous is not None and frame.sequence <= previous:
                    error = (
                        f"out-of-order {frame.side} command sequence: "
                        f"{frame.sequence} <= {previous}"
                    )
                    with self._lock:
                        self._pending.pop(frame.side, None)
                        self._last_received[frame.side] = None
                        self._stale_reported[frame.side] = False
                    self.get_logger().error(error)
                    continue
                latest_sequence[frame.side] = frame.sequence
                received_at = time.monotonic()
                with self._lock:
                    self._pending[frame.side] = (frame, received_at)
                    self._last_received[frame.side] = received_at
                    self._stale_reported[frame.side] = False

    def _receive_loop(self) -> None:
        while not self._closed.is_set():
            try:
                connection, address = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self._connection = connection
            self._clear_connection_state()
            self.get_logger().info(
                f"DeepCybo hand command client connected: {address[0]}:{address[1]}"
            )
            try:
                self._receive_connection(connection)
            except Exception as exc:
                if not self._closed.is_set():
                    self.get_logger().error(
                        f"hand command stream closed: {type(exc).__name__}: {exc}"
                    )
            finally:
                connection.close()
                self._connection = None
                self._clear_connection_state()

    def _publish_pending(self) -> None:
        now = time.monotonic()
        with self._lock:
            ready = []
            for side, pending in list(self._pending.items()):
                frame, received_at = pending
                if now - received_at <= self._stale_timeout_sec:
                    ready.append(frame)
                self._pending.pop(side, None)
            stale_sides = []
            for side, received_at in self._last_received.items():
                if (
                    received_at is not None
                    and now - received_at > self._stale_timeout_sec
                    and not self._stale_reported[side]
                ):
                    self._stale_reported[side] = True
                    stale_sides.append(side)

        for frame in ready:
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = self._joint_names[frame.side]
            message.position = list(frame.qpos)
            self._publishers[frame.side].publish(message)
        for side in stale_sides:
            self.get_logger().warn(
                f"{side} hand command stream is stale; publication stopped"
            )

    def close(self) -> None:
        self._closed.set()
        for connection in (self._connection, self._server):
            if connection is not None:
                try:
                    connection.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                connection.close()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._clear_connection_state()

    def destroy_node(self):
        self.close()
        return super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5017)
    parser.add_argument("--stale-timeout-sec", type=float, default=0.25)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = WujiCommandBridge(
        args.host,
        args.port,
        args.stale_timeout_sec,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
