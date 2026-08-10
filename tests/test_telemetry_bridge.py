"""Integration tests and shared helpers for the telemetry simulator."""

import asyncio
import json
import socket
import time
from collections.abc import Callable
from pathlib import Path

from src.ros2_compat import CompatNode


def free_port() -> int:
    """Return an available TCP port bound on the loopback interface."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.bind(("127.0.0.1", 0))
        return int(listener.getsockname()[1])


async def wait_for(predicate: Callable[[], bool], timeout_s: float = 2.0) -> None:
    """Wait until a predicate succeeds or raise after the timeout."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.01)
    raise AssertionError("condition was not met before timeout")


def test_register_config_has_six_contiguous_registers() -> None:
    """The supplied register map exposes one contiguous FC03 block."""
    payload = json.loads(Path("config/plc_registers.json").read_text(encoding="utf-8"))
    assert [item["address"] for item in payload["registers"]] == list(range(6))


async def test_compat_node_delivers_json_payload() -> None:
    """A native node dispatches published JSON strings to its subscriber."""
    node = CompatNode("test")
    received: list[str] = []
    node.create_subscription("/amr/telemetry", received.append)
    node.create_publisher("/amr/telemetry")('{"seq": 1}')
    await asyncio.sleep(0)
    assert received == ['{"seq": 1}']
    node.shutdown()


def test_compat_node_allows_timer_setup_before_spin() -> None:
    """Timer registration does not require an already-running event loop."""
    node = CompatNode("timer-setup")
    node.create_timer(1.0, lambda: None)
    node.shutdown()


async def test_subscriber_shutdown_stops_its_queued_messages() -> None:
    """A subscriber shutdown during delivery prevents a later queued callback."""
    publisher_node = CompatNode("publisher")
    subscriber_node = CompatNode("subscriber")
    received: list[str] = []

    def receive(payload: str) -> None:
        received.append(payload)
        subscriber_node.shutdown()

    subscriber_node.create_subscription("/amr/telemetry", receive)
    publish = publisher_node.create_publisher("/amr/telemetry")
    publish('{"seq": 1}')
    publish('{"seq": 2}')

    await asyncio.sleep(0)
    assert received == ['{"seq": 1}']
    publisher_node.shutdown()
