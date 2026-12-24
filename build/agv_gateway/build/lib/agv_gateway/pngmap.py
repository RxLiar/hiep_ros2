"""pngmap.py - an OccupancyGrid as a PNG for the browser, with the standard library only (zlib + struct)."""
from __future__ import annotations

import struct
import zlib
from array import array

FREE, OCCUPIED, UNKNOWN = 254, 0, 205


def _chunk(tag: bytes, data: bytes) -> bytes:
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)


def _table() -> bytes:
    t = bytearray(256)
    for byte in range(256):
        v = byte - 256 if byte > 127 else byte                       # int8 as stored in OccupancyGrid.data
        t[byte] = UNKNOWN if v < 0 else max(0, min(FREE, round(FREE - v * (FREE - OCCUPIED) / 100.0)))
    return bytes(t)


_TABLE = _table()


def occupancy_png(width: int, height: int, data) -> bytes:
    """Gray 8-bit PNG. ROS row 0 is the bottom of the map, so the rows are flipped (north up)."""
    if width <= 0 or height <= 0 or len(data) != width * height:
        raise ValueError("data size does not match width*height")
    buf = array("b", data).tobytes().translate(_TABLE)
    rows = [b"\x00" + buf[y * width:(y + 1) * width] for y in range(height - 1, -1, -1)]
    return (b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + _chunk(b"IDAT", zlib.compress(b"".join(rows), 6)) + _chunk(b"IEND", b""))


def decode_png_gray(png: bytes) -> tuple[int, int, list[bytes]]:
    """Tiny decoder for the tests (filter type 0 only, which is what occupancy_png writes)."""
    return _decode(png)


def _decode(png: bytes):
    pos, idat, width, height = 8, b"", 0, 0
    while pos < len(png):
        (length,) = struct.unpack(">I", png[pos:pos + 4])
        tag, body = png[pos + 4:pos + 8], png[pos + 8:pos + 8 + length]
        (crc,) = struct.unpack(">I", png[pos + 8 + length:pos + 12 + length])
        if zlib.crc32(tag + body) & 0xFFFFFFFF != crc:
            raise ValueError(f"bad CRC in {tag!r}")
        if tag == b"IHDR":
            width, height = struct.unpack(">II", body[:8])
        elif tag == b"IDAT":
            idat += body
        pos += 12 + length
    raw = zlib.decompress(idat)
    rows = []
    for y in range(height):
        row = raw[y * (width + 1):(y + 1) * (width + 1)]
        assert row[0] == 0
        rows.append(row[1:])
    return width, height, rows
