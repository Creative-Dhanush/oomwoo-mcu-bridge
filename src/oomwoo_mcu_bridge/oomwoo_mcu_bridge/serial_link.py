"""Serial transport for the OOMWOO CPU/MCU link.

Wraps a serial-like device (a real UART, or the pseudo-terminal published by
``ow_sim_mcu``) and turns it into a stream of decoded frames plus a
``send()`` for outbound ones.

Two deliberate choices worth knowing about:

* **The codec is not reimplemented here.** Every byte-level detail -- header
  layout, endianness, CRC-16/CCITT-FALSE, payload packing -- comes from
  ``oomwoo_mcu_frame``, the vendored copy of the reference codec from
  ``makerspet/oomwoo``. A second implementation of a wire format is a second
  place for it to be subtly wrong.

* **The buffering is.** The reference's own ``StreamDecoder.feed()`` clears its
  entire buffer whenever it cannot find the magic bytes ``OW`` anywhere in it.
  That is fine for whole-frame test vectors, but a real ``read()`` can end
  exactly one byte into a frame -- leaving a lone ``b"O"`` in the buffer, which
  the reference then discards, so the frame that byte belonged to is lost and
  the decoder only recovers at the *next* frame. For periodic telemetry that
  is a shrug; for a ``SAFETY_EVENT`` it is not. The firmware's C++
  ``ow::StreamDecoder`` already diverges from the reference in exactly this one
  place, and ``FrameStreamDecoder`` below makes the CPU side match it.
"""

from __future__ import annotations

import os
import struct
import termios
import tty
from typing import Iterator, List

from .oomwoo_mcu_frame import (
    CRC_SIZE,
    HEADER_FORMAT,
    HEADER_SIZE,
    MAGIC,
    MAX_PAYLOAD_SIZE,
    Frame,
    FrameDecodeError,
    MessageType,
    decode_frame,
    encode_frame,
)


class FrameStreamDecoder:
    """Incremental decoder that keeps a trailing partial magic byte.

    Behaviour matches ``ow::StreamDecoder`` in the firmware: buffer partial
    frames across feeds, resync by exactly one byte on a bad CRC or version so
    an ``OW`` occurring by chance inside a payload does not discard more than
    it has to, and never throw away a trailing byte that could be the start of
    the next frame's magic.
    """

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.dropped_frame_count = 0

    def feed(self, chunk: bytes) -> List[Frame]:
        self._buffer.extend(chunk)
        frames: List[Frame] = []

        while True:
            magic_at = self._buffer.find(MAGIC)
            if magic_at < 0:
                # No complete magic. Keep only a trailing byte that could be
                # its first half -- this is the divergence from the reference.
                if self._buffer and self._buffer[-1:] == MAGIC[:1]:
                    del self._buffer[:-1]
                else:
                    self._buffer.clear()
                break
            if magic_at:
                del self._buffer[:magic_at]
            if len(self._buffer) < HEADER_SIZE:
                break

            payload_len = struct.unpack(HEADER_FORMAT, self._buffer[:HEADER_SIZE])[5]
            if payload_len > MAX_PAYLOAD_SIZE:
                del self._buffer[0]
                continue

            frame_len = HEADER_SIZE + payload_len + CRC_SIZE
            if len(self._buffer) < frame_len:
                break

            candidate = bytes(self._buffer[:frame_len])
            try:
                frames.append(decode_frame(candidate))
                del self._buffer[:frame_len]
            except FrameDecodeError:
                self.dropped_frame_count += 1
                del self._buffer[0]

        return frames


class OwSerialLink:
    """A framed, non-blocking connection to the MCU."""

    def __init__(self, device: str) -> None:
        self._device = device
        # O_NONBLOCK so a quiet MCU never stalls the ROS 2 executor. O_NOCTTY
        # because a serial device must not become this process's controlling
        # terminal -- otherwise a hangup on the line could signal the node.
        self._fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            # TCSANOW, not tty.setraw()'s default TCSAFLUSH: TCSAFLUSH discards
            # whatever is already queued, which on a freshly opened link is the
            # MCU's boot-time MCU_HELLO.
            tty.setraw(self._fd, termios.TCSANOW)
        except termios.error:
            # Not a tty (a regular file or socket in a test). Framing does not
            # care; only real serial devices need the line discipline flattened.
            pass

        self._decoder = FrameStreamDecoder()
        self._sequence = 0
        self._tx_error_count = 0

    # -- properties --------------------------------------------------------

    @property
    def device(self) -> str:
        return self._device

    @property
    def dropped_frame_count(self) -> int:
        """Frames discarded for a bad CRC or version (the CRC-drop counter
        SOFTWARE_INTERFACES.md wants on /diagnostics)."""
        return self._decoder.dropped_frame_count

    @property
    def tx_error_count(self) -> int:
        return self._tx_error_count

    # -- io ----------------------------------------------------------------

    def read_frames(self) -> Iterator[Frame]:
        """Every frame available right now. Never blocks."""
        while True:
            try:
                chunk = os.read(self._fd, 4096)
            except BlockingIOError:
                return
            except OSError:
                # EIO here is the MCU end going away. Treated as "nothing to
                # read": the lifecycle node's heartbeat/telemetry watchdog is
                # what decides the link is dead, so there is one place that
                # decision gets made rather than two.
                return
            if not chunk:
                return
            for frame in self._decoder.feed(chunk):
                yield frame

    def send(self, message_type: MessageType, payload: bytes = b"") -> int:
        """Frame and write one message. Returns the sequence number used."""
        sequence = self._sequence
        raw = encode_frame(message_type, payload, sequence=sequence)
        try:
            written = os.write(self._fd, raw)
            if written != len(raw):
                # A partial write would put a torn frame on the wire; the MCU
                # would resync past it, but the command is lost either way, so
                # it is counted rather than silently retried (a retry would
                # reorder against later commands).
                self._tx_error_count += 1
        except OSError:
            self._tx_error_count += 1
            return sequence
        self._sequence = (self._sequence + 1) & 0xFFFF
        return sequence

    def close(self) -> None:
        if self._fd >= 0:
            try:
                os.close(self._fd)
            finally:
                self._fd = -1
