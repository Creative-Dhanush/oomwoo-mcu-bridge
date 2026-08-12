"""Unit tests for the bridge's framing layer.

These exist mainly to pin down the one place ``FrameStreamDecoder``
deliberately diverges from the vendored upstream reference: keeping a trailing
partial magic byte across feeds. That divergence is a behaviour claim, so it
gets a test that fails if someone "simplifies" it back to the reference's
version -- including a test that demonstrates the reference genuinely does lose
data in that case, so the divergence is justified by evidence rather than by
assertion.

No ROS 2 involved: this is pure byte handling.
"""

import struct

from oomwoo_mcu_bridge.oomwoo_mcu_frame import (
    MessageType,
    StreamDecoder as ReferenceStreamDecoder,
    encode_frame,
    pack_fast_telemetry,
    pack_heartbeat,
)
from oomwoo_mcu_bridge.serial_link import FrameStreamDecoder


def telemetry_frame(sequence=0, left_ticks=0):
    return encode_frame(
        MessageType.FAST_TELEMETRY,
        pack_fast_telemetry(timestamp_ms=sequence * 20, left_ticks=left_ticks, right_ticks=left_ticks),
        sequence=sequence,
    )


def test_whole_frame_decodes():
    decoder = FrameStreamDecoder()
    frames = decoder.feed(telemetry_frame(sequence=7))
    assert len(frames) == 1
    assert frames[0].sequence == 7
    assert frames[0].message_type == int(MessageType.FAST_TELEMETRY)


def test_two_glued_frames_both_decode():
    decoder = FrameStreamDecoder()
    frames = decoder.feed(telemetry_frame(sequence=1) + telemetry_frame(sequence=2))
    assert [f.sequence for f in frames] == [1, 2]


def test_frame_split_across_feeds():
    raw = telemetry_frame(sequence=3)
    decoder = FrameStreamDecoder()
    assert decoder.feed(raw[:6]) == []
    frames = decoder.feed(raw[6:])
    assert [f.sequence for f in frames] == [3]


def test_byte_at_a_time_still_decodes():
    """The case the reference loses. This is the whole reason for the divergence."""
    raw = telemetry_frame(sequence=4)
    decoder = FrameStreamDecoder()
    emitted = []
    for i in range(len(raw)):
        emitted.extend(decoder.feed(raw[i : i + 1]))
    assert [f.sequence for f in emitted] == [4]


def test_reference_decoder_really_does_lose_the_byte_at_a_time_case():
    """Evidence for the divergence, not a test of our code.

    If a future upstream release fixes this, this test fails -- which is the
    signal to drop FrameStreamDecoder and go back to using the reference
    directly. That is a good failure to have.
    """
    raw = telemetry_frame(sequence=5)
    reference = ReferenceStreamDecoder()
    emitted = []
    for i in range(len(raw)):
        emitted.extend(reference.feed(raw[i : i + 1]))
    assert emitted == [], "upstream StreamDecoder now handles byte-at-a-time input; FrameStreamDecoder is obsolete"


def test_trailing_partial_magic_is_preserved():
    """A read ending on the frame's first magic byte must not lose the frame."""
    raw = telemetry_frame(sequence=6)
    decoder = FrameStreamDecoder()
    assert decoder.feed(raw[:1]) == []  # just b"O"
    frames = decoder.feed(raw[1:])
    assert [f.sequence for f in frames] == [6]


def test_leading_garbage_is_skipped():
    decoder = FrameStreamDecoder()
    frames = decoder.feed(b"\x00\x01\x02garbage" + telemetry_frame(sequence=8))
    assert [f.sequence for f in frames] == [8]


def test_bad_crc_is_counted_and_resynced_past():
    raw = bytearray(telemetry_frame(sequence=9))
    raw[-1] ^= 0xFF
    good = telemetry_frame(sequence=10)

    decoder = FrameStreamDecoder()
    frames = decoder.feed(bytes(raw) + good)
    assert [f.sequence for f in frames] == [10]
    assert decoder.dropped_frame_count == 1


def test_oversized_payload_length_is_resynced_not_trusted():
    """A corrupted length field must not make the decoder wait forever."""
    header = struct.pack(HEADER_FORMAT_LOCAL, b"OW", 1, 0, 0, int(MessageType.HEARTBEAT), 9999)
    decoder = FrameStreamDecoder()
    frames = decoder.feed(header + telemetry_frame(sequence=11))
    assert [f.sequence for f in frames] == [11]


def test_heartbeat_round_trips():
    decoder = FrameStreamDecoder()
    frames = decoder.feed(encode_frame(MessageType.HEARTBEAT, pack_heartbeat(1234, 2), sequence=12))
    assert len(frames) == 1
    assert struct.unpack("<IB", frames[0].payload) == (1234, 2)


HEADER_FORMAT_LOCAL = "<2sBBHHH"
