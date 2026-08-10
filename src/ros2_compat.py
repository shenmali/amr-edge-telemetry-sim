"""ROS 2 node abstractions with an asyncio fallback for native execution."""

from __future__ import annotations

import asyncio
from abc import ABC, abstractmethod
from collections import defaultdict
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Coroutine, TypeAlias

try:
    import rclpy

    ROS2_AVAILABLE = True
except ImportError:
    rclpy = None  # type: ignore[assignment]
    ROS2_AVAILABLE = False


Publisher: TypeAlias = Callable[[str], None]
SubscriptionCallback: TypeAlias = Callable[[str], None]
TimerCallback: TypeAlias = Callable[[], None]


class NodeAPI(ABC):
    """The small node interface shared by ROS 2 and native runtimes."""

    @property
    @abstractmethod
    def runtime(self) -> str:
        """Return the active node implementation name for status displays."""

    @abstractmethod
    def create_publisher(self, topic: str) -> Publisher:
        """Create a publisher that sends JSON string payloads to ``topic``.

        Args:
            topic: The topic name to publish to.

        Returns:
            A function accepting one JSON string payload.
        """

    @abstractmethod
    def create_subscription(self, topic: str, callback: SubscriptionCallback) -> None:
        """Register ``callback`` to receive JSON strings from ``topic``.

        Args:
            topic: The topic name to subscribe to.
            callback: Function invoked with each published JSON string.
        """

    @abstractmethod
    def create_timer(self, period_s: float, callback: TimerCallback) -> None:
        """Schedule ``callback`` to run repeatedly after ``period_s`` seconds.

        Args:
            period_s: Interval between invocations, in seconds.
            callback: Function invoked on every timer tick.
        """

    @abstractmethod
    def spin(self) -> None:
        """Run the node event loop until the runtime is stopped."""

    @abstractmethod
    def spin_once(self) -> None:
        """Service ready callbacks without blocking the asyncio event loop."""

    @abstractmethod
    def shutdown(self) -> None:
        """Release node resources and stop scheduled work."""


@dataclass(eq=False)
class _Subscription:
    """A callback and its dedicated native-runtime message queue."""

    callback: SubscriptionCallback
    queue: asyncio.Queue[str]
    active: bool = True


_TOPIC_REGISTRY: dict[str, list[_Subscription]] = defaultdict(list)


class CompatNode(NodeAPI):
    """An asyncio-backed node used when ROS 2 is unavailable."""

    def __init__(self, name: str) -> None:
        """Create a native node with the supplied name.

        Args:
            name: Human-readable node name.
        """
        self.name = name
        self._subscriptions: list[tuple[str, _Subscription]] = []
        self._pending_timers: list[tuple[float, TimerCallback]] = []
        self._tasks: set[asyncio.Task[None]] = set()
        self._shutdown = False

    @property
    def runtime(self) -> str:
        """Identify the native asyncio compatibility runtime."""
        return "compat"

    def create_publisher(self, topic: str) -> Publisher:
        """Create a publisher that enqueues JSON strings for topic subscribers.

        Args:
            topic: The topic name to publish to.

        Returns:
            A function accepting one JSON string payload.
        """
        def publish(payload: str) -> None:
            if self._shutdown:
                return
            if not isinstance(payload, str):
                raise TypeError("native publishers accept JSON strings")
            for subscription in tuple(_TOPIC_REGISTRY[topic]):
                subscription.queue.put_nowait(payload)
                self._schedule(self._dispatch(subscription))

        return publish

    def create_subscription(self, topic: str, callback: SubscriptionCallback) -> None:
        """Register a callback with one queue dedicated to this subscription.

        Args:
            topic: The topic name to subscribe to.
            callback: Function invoked with each published JSON string.
        """
        subscription = _Subscription(callback=callback, queue=asyncio.Queue())
        _TOPIC_REGISTRY[topic].append(subscription)
        self._subscriptions.append((topic, subscription))

    def create_timer(self, period_s: float, callback: TimerCallback) -> None:
        """Schedule a periodic native-runtime callback.

        Args:
            period_s: Interval between invocations, in seconds.
            callback: Function invoked on every timer tick.
        """
        if period_s <= 0:
            raise ValueError("timer period must be greater than zero")
        try:
            asyncio.get_running_loop()
        except RuntimeError:
            self._pending_timers.append((period_s, callback))
            return
        self._schedule(self._run_timer(period_s, callback))

    def spin(self) -> None:
        """Run the current asyncio loop until stopped when it is not running."""
        loop = asyncio.get_event_loop()
        if not loop.is_running():
            for period_s, callback in self._pending_timers:
                task = loop.create_task(self._run_timer(period_s, callback))
                self._tasks.add(task)
                task.add_done_callback(self._tasks.discard)
            self._pending_timers.clear()
            loop.run_forever()

    def spin_once(self) -> None:
        """Compatibility callbacks are already scheduled on the asyncio loop."""
        return None

    def shutdown(self) -> None:
        """Cancel pending work and unregister this node's subscriptions."""
        if self._shutdown:
            return
        self._shutdown = True
        for topic, subscription in self._subscriptions:
            subscription.active = False
            _TOPIC_REGISTRY[topic].remove(subscription)
            if not _TOPIC_REGISTRY[topic]:
                del _TOPIC_REGISTRY[topic]
        self._subscriptions.clear()
        self._pending_timers.clear()
        for task in tuple(self._tasks):
            task.cancel()

    def _schedule(self, coroutine: Coroutine[Any, Any, None]) -> None:
        """Track an asyncio task so shutdown can cancel it safely."""
        task = asyncio.get_running_loop().create_task(coroutine)
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)

    async def _dispatch(self, subscription: _Subscription) -> None:
        """Deliver queued messages while preserving queue ownership."""
        try:
            while not subscription.queue.empty() and subscription.active:
                subscription.callback(subscription.queue.get_nowait())
        except asyncio.CancelledError:
            raise

    async def _run_timer(self, period_s: float, callback: TimerCallback) -> None:
        """Invoke a callback periodically until cancellation."""
        try:
            while not self._shutdown:
                await asyncio.sleep(period_s)
                if not self._shutdown:
                    callback()
        except asyncio.CancelledError:
            raise


class _RclpyNode(NodeAPI):
    """Thin adapter that translates JSON strings to ROS ``String`` messages."""

    def __init__(self, name: str) -> None:
        """Create a ROS node, initializing rclpy if necessary.

        Args:
            name: ROS node name.
        """
        if rclpy is None:
            raise RuntimeError("rclpy is not available")
        from std_msgs.msg import String

        self._string_type = String
        self._owns_context = not rclpy.ok()
        if self._owns_context:
            rclpy.init(args=None)
        self._node = rclpy.create_node(name)

    @property
    def runtime(self) -> str:
        """Identify the native ROS 2 runtime."""
        return "rclpy"

    def create_publisher(self, topic: str) -> Publisher:
        """Create a ROS publisher encoding JSON in ``String.data``.

        Args:
            topic: The ROS topic name.

        Returns:
            A function accepting one JSON string payload.
        """
        publisher = self._node.create_publisher(self._string_type, topic, 10)

        def publish(payload: str) -> None:
            message = self._string_type()
            message.data = payload
            publisher.publish(message)

        return publish

    def create_subscription(self, topic: str, callback: SubscriptionCallback) -> None:
        """Register a ROS subscription that forwards ``String.data``.

        Args:
            topic: The ROS topic name.
            callback: Function invoked with each JSON string payload.
        """
        self._node.create_subscription(
            self._string_type, topic, lambda message: callback(message.data), 10
        )

    def create_timer(self, period_s: float, callback: TimerCallback) -> None:
        """Create a ROS periodic timer.

        Args:
            period_s: Interval between invocations, in seconds.
            callback: Function invoked on every timer tick.
        """
        self._node.create_timer(period_s, callback)

    def spin(self) -> None:
        """Spin the underlying ROS node."""
        if rclpy is None:
            raise RuntimeError("rclpy is not available")
        rclpy.spin(self._node)

    def spin_once(self) -> None:
        """Dispatch ready ROS callbacks without holding the asyncio loop."""
        if rclpy is None:
            raise RuntimeError("rclpy is not available")
        rclpy.spin_once(self._node, timeout_sec=0.0)

    def shutdown(self) -> None:
        """Destroy the ROS node and its context when owned by this adapter."""
        self._node.destroy_node()
        if self._owns_context and rclpy is not None:
            rclpy.shutdown()


def create_node(name: str) -> NodeAPI:
    """Create a ROS-backed node when possible, otherwise an asyncio node.

    Args:
        name: Name for the new node.

    Returns:
        A node implementing the common compatibility interface.
    """
    if ROS2_AVAILABLE:
        return _RclpyNode(name)
    return CompatNode(name)
