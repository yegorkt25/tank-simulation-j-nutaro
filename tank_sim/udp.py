"""Network: command packets and UDP I/O to the real driver (Fig. 2.10, §2.2.4, §2.3)."""

from __future__ import annotations

import struct
from collections import deque

from tank_sim.computer.motor_config import MotorRegisters


class CommandPacket:
    """
    §2.2.4: 10 bytes — two *values* for left/right (here: duty 0..1) plus padding in the
    C++ case study. We store two throttles and two optional forward/reverse flags.
    """

    _STRUCT = struct.Struct("!2fbb")  # 4+4+1+1 = 10 bytes; forward flags 0/1, rest padding in wire if needed

    def __init__(
        self,
        left_throttle: float = 0.0,
        right_throttle: float = 0.0,
        left_forward: bool = True,
        right_forward: bool = True,
    ) -> None:
        self._left_throttle = max(0.0, min(1.0, left_throttle))
        self._right_throttle = max(0.0, min(1.0, right_throttle))
        self._left_forward = left_forward
        self._right_forward = right_forward

    @classmethod
    def from_bytes_10(cls, b: bytes) -> "CommandPacket":
        if len(b) < 10:
            raise ValueError("need at least 10 bytes")
        lt, rt, lfb, rfb = cls._STRUCT.unpack(b[:10])
        return cls(
            left_throttle=lt,
            right_throttle=rt,
            left_forward=bool(lfb),
            right_forward=bool(rfb),
        )

    def to_bytes_10(self) -> bytes:
        return self._STRUCT.pack(
            self._left_throttle,
            self._right_throttle,
            1 if self._left_forward else 0,
            1 if self._right_forward else 0,
        )

    def to_motor_registers(self) -> MotorRegisters:
        """Map duty [0,1] to 8-bit on-time and s / direction (see Fig. 2.6, §2.2.4)."""
        return MotorRegisters.from_duties(
            self._left_throttle,
            self._right_throttle,
            left_forward=self._left_forward,
            right_forward=self._right_forward,
        )

    def get_left_throttle(self) -> float:
        return self._left_throttle

    def get_right_throttle(self) -> float:
        return self._right_throttle

    def get_packet_size(self) -> int:
        return 10


class UDPSocket:
    """
    Receives operator commands; §2.3: ``pendingInput`` in the main loop (diagram: ``isPending``).
    Production code would bind a real UDP port; here a ``deque`` of datagrams supports tests.
    """

    def __init__(self) -> None:
        self._inbound: deque[bytes] = deque()

    def enqueue_datagram(self, data: bytes) -> None:
        """Test / driver hook: push a raw datagram as if it arrived from the network."""
        self._inbound.append(data)

    def send(self, data: bytes, *args: object, **kwargs: object) -> None:
        """Outbound path (optional for the interactive sim in §2.3)."""
        return

    def receive(self) -> bytes | None:
        """Pop one datagram, or ``None`` if the queue is empty."""
        if not self._inbound:
            return None
        return self._inbound.popleft()

    def is_pending(self) -> bool:
        """Diagram ``isPending`` — whether ``receive`` would return data."""
        return bool(self._inbound)

    def pending_input(self) -> bool:
        """Book §2.3 name for ``is_pending``."""
        return self.is_pending()
