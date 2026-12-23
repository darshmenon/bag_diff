#!/usr/bin/env python3
"""Write the synthetic sample bags. Standard library only."""

import sqlite3
import struct
import zlib
from pathlib import Path

SECOND = 1_000_000_000
TYPES = {
    "/scan": "sensor_msgs/msg/LaserScan",
    "/odom": "nav_msgs/msg/Odometry",
    "/cmd_vel": "geometry_msgs/msg/Twist",
    "/tf": "tf2_msgs/msg/TFMessage",
}
# Only TF payloads are ever decoded, so other messages carry an empty CDR body.
EMPTY = b"\x00\x01\x00\x00"


def encode_tf(time_ns, transforms):
    """Serialize (parent, child, x, y, yaw_quat_z, yaw_quat_w) tuples as CDR."""
    out = bytearray()

    def put(fmt, align, *values):
        out.extend(b"\0" * (-len(out) % align))
        out.extend(struct.pack("<" + fmt, *values))

    def string(text):
        raw = text.encode() + b"\0"
        put("I", 4, len(raw))
        out.extend(raw)

    put("I", 4, len(transforms))
    for parent, child, x, y, qz, qw in transforms:
        put("iI", 4, *divmod(time_ns, SECOND))
        string(parent)
        string(child)
        put("7d", 8, x, y, 0.0, 0.0, 0.0, qz, qw)
    return EMPTY + bytes(out)


def messages(regressed=False):
    """Ten seconds of a robot driving straight at 0.2 m/s."""
    out = []
    for i in range(200):  # 20 Hz
        t = SECOND + i * SECOND // 20
        x = 0.01 * i
        if regressed and i >= 120:
            x += 1.5  # localization jump in map -> odom
        out.append(("/tf", t, encode_tf(t, [
            ("map", "odom", x - 0.01 * i, 0.0, 0.0, 1.0),
            ("odom", "base_link", 0.01 * i, 0.0, 0.0, 1.0),
        ])))
        out.append(("/odom", t, EMPTY))
    for i in range(100):  # 10 Hz
        if regressed and (40 <= i < 55 or i % 7 == 3):
            continue  # 1.5 s dropout plus scattered drops
        out.append(("/scan", SECOND + i * SECOND // 10, EMPTY))
    if not regressed:
        out.extend(("/cmd_vel", SECOND + i * SECOND // 10, EMPTY) for i in range(100))
    return sorted(out, key=lambda m: m[1])


def write_sqlite(path, msgs):
    path = Path(path)
    if path.exists():
        path.unlink()
    db = sqlite3.connect(path)
    db.executescript(
        "CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,"
        " serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL);"
        "CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL,"
        " timestamp INTEGER NOT NULL, data BLOB NOT NULL);"
    )
    topics = sorted({m[0] for m in msgs})
    db.executemany("INSERT INTO topics VALUES (?,?,?,'cdr','')",
                   [(i, t, TYPES[t]) for i, t in enumerate(topics, 1)])
    db.executemany("INSERT INTO messages(topic_id, timestamp, data) VALUES (?,?,?)",
                   [(topics.index(t) + 1, ns, data) for t, ns, data in msgs])
    db.commit()
    db.close()


def record(opcode, body):
    return struct.pack("<BQ", opcode, len(body)) + body


def text(value):
    return struct.pack("<I", len(value)) + value.encode()


def write_mcap(path, msgs, chunked=False, compression="", compress=None):
    topics = sorted({m[0] for m in msgs})
    body = b""
    for i, topic in enumerate(topics, 1):
        body += record(0x03, struct.pack("<H", i) + text(TYPES[topic]) + text("ros2msg") + text(""))
        body += record(0x04, struct.pack("<HH", i, i) + text(topic) + text("cdr") + text(""))
    for seq, (topic, ns, data) in enumerate(msgs):
        head = struct.pack("<HIQQ", topics.index(topic) + 1, seq, ns, ns)
        body += record(0x05, head + data)
    if chunked:
        head = struct.pack("<QQQI", msgs[0][1], msgs[-1][1], len(body), zlib.crc32(body))
        data = compress(body) if compress else body
        body = record(0x06, head + text(compression) + struct.pack("<Q", len(data)) + data)
    magic = b"\x89MCAP0\r\n"
    Path(path).write_bytes(
        magic
        + record(0x01, text("ros2") + text("bag_diff samples"))
        + body
        + record(0x0F, struct.pack("<I", 0))
        + record(0x02, struct.pack("<QQI", 0, 0, 0))
        + magic
    )


if __name__ == "__main__":
    out = Path(__file__).parent / "samples"
    out.mkdir(exist_ok=True)
    write_mcap(out / "baseline.mcap", messages())
    write_sqlite(out / "regressed.db3", messages(regressed=True))
