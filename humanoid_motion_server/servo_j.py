"""Public ServoJ transport helper hosted on the existing middleware ROS executor."""
from __future__ import annotations

from typing import Callable, Mapping

from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import JointState

try:
    from humanoid_motion_interfaces.msg import Status
except ImportError:  # pragma: no cover - fallback when interfaces not generated
    Status = None


class ServoJServer:
    """Expose per-group ServoJ subscriptions alongside measured state and health topics.

    This matches the unified Robot API ServoJ contract consumed by
    ``middleware.core.control.servo_j.ProfileServoJ`` and LeRobot/DAgger clients.
    """

    def __init__(
        self,
        node,
        groups: Mapping[str, str],
        on_command: Callable[[str, JointState], None],
        *,
        callback_group=None,
        state_topic: str = "/status/motion/joint_states",
        status_topic: str = "/status/motion/status",
    ) -> None:
        self.node = node
        self.groups = dict(groups)
        self.state_topic = state_topic
        self.status_topic = status_topic
        self._last_status: tuple[int, str] | None = None

        state_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.state = node.create_publisher(
            JointState, state_topic, state_qos
        )
        status_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status = (
            node.create_publisher(Status, status_topic, status_qos)
            if Status is not None
            else None
        )
        command_qos = QoSProfile(
            depth=4,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.subscriptions = {}
        for group, endpoint in self.groups.items():
            sub_kwargs = {}
            if callback_group is not None:
                sub_kwargs["callback_group"] = callback_group
            self.subscriptions[group] = node.create_subscription(
                JointState,
                endpoint,
                lambda message, g=group: on_command(g, message),
                command_qos,
                **sub_kwargs,
            )

    def update_status(self, ready: bool, fresh: bool) -> None:
        """Publish latched motion health code (DRIVER_FAULT / STATE_STALE / OK)."""
        if self.status is None or Status is None:
            return
        if not ready:
            code, message = int(Status.DRIVER_FAULT), "hardware not ready"
        elif not fresh:
            code, message = int(Status.STATE_STALE), "joint feedback stale"
        else:
            code, message = int(Status.OK), "ok"
        current = (code, message)
        if current == self._last_status:
            return
        self._last_status = current
        self.status.publish(Status(code=code, message=message))

