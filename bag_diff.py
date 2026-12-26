#!/usr/bin/env python3
"""Regression diff for two rosbag2 recordings (sqlite3 or MCAP)."""

import argparse
import fnmatch
import html
import json
import math
import re
import sqlite3
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

TF_TYPE = "tf2_msgs/msg/TFMessage"
STATIC_TOPICS = {"/tf_static"}
ODOM_TYPE = "nav_msgs/msg/Odometry"
TWIST_TYPES = ("geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped")
MCAP_MAGIC = b"\x89MCAP0\r\n"


class BagError(Exception):
    pass


HINT = ("Pass a rosbag2 .db3 or .mcap file, or the bag directory that `ros2 bag record` wrote, "
        "or run `bag_diff --demo` to see an example without any bag.")

# why a failed check matters and what to do about it
HELP = {
    "missing": ("a topic the known-good run published is silent now, so whatever consumes it gets nothing",
                "check that the publishing node started and that the topic was recorded; use --ignore if it is meant to be gone"),
    "type": ("consumers decode with the old message type and will fail or misread the data",
             "revert the message type change, or record a new baseline if the change is intended"),
    "count": ("the run produced noticeably fewer or more messages, so a node dropped data, stalled or ran a different scenario",
              "compare run length and scenario, then look for dropped frames or CPU load; widen --count-tol or --tolerance TOPIC=PERCENT if intended"),
    "rate": ("the publishing frequency changed, usually from load or a changed timer, which affects filters and control loops",
             "check CPU load and timer settings of the publisher; widen --rate-tol or --tolerance TOPIC=PERCENT if intended"),
    "gap": ("a long silence is a stall or dropout, even when the average rate still looks fine",
            "look at what ran in that window (logs, CPU, disk); raise --gap-factor or --min-gap for bursty topics"),
    "tf": ("a transform that existed in the baseline is gone, so lookups through it fail",
           "check the node that broadcasts this transform and its parent frame"),
    "tf_jump": ("the pose jumps more often than before, a sign of localization or odometry glitches",
                "inspect the pose source around the jump; raise --jump-translation or --jump-rotation if the jumps are expected"),
    "distance": ("the robot drove a different distance, so it may have stalled, never started or taken another path",
                 "check the planner and controller logs; widen --distance-tol if the path is meant to differ"),
    "final_pose": ("the run ended somewhere else than the known-good run, so the goal may not have been reached",
                   "check that both runs got the same goal; widen --pose-tol or --yaw-tol if that spread is normal"),
    "speed": ("a higher speed was commanded than in the known-good run, which can break a safety or tuning limit",
              "check the controller's velocity limits; widen --speed-tol if intended"),
}


class Bag:
    def __init__(self, values=False):
        self.values = values  # also decode odometry and velocity commands
        self.odom = {}  # topic -> [(time_ns, x, y, yaw)]
        self.cmd = {}  # topic -> [(linear speed, angular speed)]
        self.types = {}
        self.stamps = {}  # topic -> receive times in ns
        self.tf = {}  # (parent, child) -> [(time_ns, translation, quaternion)]

    def add_topic(self, topic, type_name):
        self.types.setdefault(topic, type_name)
        self.stamps.setdefault(topic, [])

    def add_message(self, topic, time_ns, data):
        self.stamps[topic].append(time_ns)
        if self.types[topic] == TF_TYPE and topic not in STATIC_TOPICS:
            for parent, child, trans, quat in decode_tf(data):
                self.tf.setdefault((parent, child), []).append((time_ns, trans, quat))
        elif self.values and self.types[topic] == ODOM_TYPE:
            self.odom.setdefault(topic, []).append((time_ns, *decode_odom(data)))
        elif self.values and self.types[topic] in TWIST_TYPES:
            self.cmd.setdefault(topic, []).append(decode_twist(data, self.types[topic].endswith("Stamped")))

    def finish(self):
        for stamps in self.stamps.values():
            stamps.sort()
        for samples in list(self.tf.values()) + list(self.odom.values()):
            samples.sort(key=lambda s: s[0])
        return self


class Cdr:
    """Just enough CDR to read a TFMessage."""

    def __init__(self, data):
        if len(data) < 4 or data[1] not in (0, 1):
            raise BagError("unsupported TF serialization (expected plain CDR)")
        self.order = "<" if data[1] == 1 else ">"
        self.data = data[4:]
        self.pos = 0

    def read(self, fmt, align):
        self.pos += -self.pos % align
        values = struct.unpack_from(self.order + fmt, self.data, self.pos)
        self.pos += struct.calcsize(self.order + fmt)
        return values

    def string(self):
        (size,) = self.read("I", 4)
        raw = self.data[self.pos:self.pos + size]
        self.pos += size
        return raw.rstrip(b"\0").decode("utf-8", "replace")


def decode_tf(data):
    try:
        cdr = Cdr(data)
        (count,) = cdr.read("I", 4)
        out = []
        for _ in range(count):
            cdr.read("iI", 4)  # header stamp
            parent = cdr.string()
            child = cdr.string()
            values = cdr.read("7d", 8)
            out.append((parent, child, values[:3], values[3:]))
        return out
    except struct.error as exc:
        raise BagError(f"truncated TF message: {exc}")


def yaw_of(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def decode_odom(data):
    """x, y and yaw of a nav_msgs/Odometry message."""
    try:
        cdr = Cdr(data)
        cdr.read("iI", 4)  # header stamp
        cdr.string()  # frame_id
        cdr.string()  # child_frame_id
        x, y, _, *quat = cdr.read("7d", 8)
    except struct.error as exc:
        raise BagError(f"truncated Odometry message: {exc}")
    if not all(map(math.isfinite, (x, y, *quat))):
        raise BagError("Odometry message holds NaN or infinity")
    return x, y, yaw_of(*quat)


def decode_twist(data, stamped):
    """Linear and angular speed of a Twist or TwistStamped message."""
    try:
        cdr = Cdr(data)
        if stamped:
            cdr.read("iI", 4)
            cdr.string()
        values = cdr.read("6d", 8)
    except struct.error as exc:
        raise BagError(f"truncated Twist message: {exc}")
    if not all(map(math.isfinite, values)):
        raise BagError("Twist message holds NaN or infinity")
    return math.hypot(*values[:3]), math.hypot(*values[3:])


def read_sqlite(path, bag):
    try:
        db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
        try:
            topics = {}
            for tid, name, type_name in db.execute("SELECT id, name, type FROM topics"):
                topics[tid] = name
                bag.add_topic(name, type_name)
            # Only the payloads that get decoded are loaded, to keep memory low on big bags.
            decoded = [TF_TYPE] + ([ODOM_TYPE, *TWIST_TYPES] if bag.values else [])
            query = (
                f"SELECT m.topic_id, m.timestamp, CASE WHEN t.type IN ({','.join('?' * len(decoded))}) THEN m.data END "
                "FROM messages m JOIN topics t ON t.id = m.topic_id"
            )
            for tid, time_ns, data in db.execute(query, decoded):
                bag.add_message(topics[tid], time_ns, data)
        finally:
            db.close()
    except sqlite3.Error as exc:
        raise BagError(f"{path}: not a readable rosbag2 sqlite3 database ({exc})")


def decompress(compression, data, size):
    """Decompress one MCAP chunk. Uses the Python package, else the command line tool."""
    if not compression:
        return data
    if compression not in ("zstd", "lz4"):
        raise BagError(f"unknown MCAP compression '{compression}'")
    try:
        if compression == "zstd":
            import zstandard

            return zstandard.ZstdDecompressor().decompress(data, max_output_size=size)
        import lz4.frame

        return lz4.frame.decompress(data)
    except ImportError:
        pass
    except Exception as exc:  # each library raises its own error type
        raise BagError(f"corrupt {compression} chunk: {exc}")
    try:
        done = subprocess.run([compression, "-d", "-q", "-c"], input=data, capture_output=True)
    except FileNotFoundError:
        package = "zstandard" if compression == "zstd" else "lz4"
        raise BagError(f"{compression} compressed MCAP needs: pip install {package}")
    if done.returncode:
        raise BagError(f"corrupt {compression} chunk")
    return done.stdout


def mcap_string(body, pos):
    (size,) = struct.unpack_from("<I", body, pos)
    pos += 4
    return body[pos:pos + size].decode("utf-8", "replace"), pos + size


def file_records(handle, path):
    while True:
        head = handle.read(9)
        if len(head) < 9:
            raise BagError(f"{path}: truncated MCAP file")
        opcode, size = struct.unpack("<BQ", head)
        if opcode in (0x02, 0x0F):  # footer, end of data
            return
        body = handle.read(size)
        if len(body) < size:
            raise BagError(f"{path}: truncated MCAP file")
        yield opcode, body


def chunk_records(data):
    pos = 0
    while pos < len(data):
        opcode, size = struct.unpack_from("<BQ", data, pos)
        pos += 9
        if pos + size > len(data):
            raise BagError("corrupt MCAP chunk: record runs past the end")
        yield opcode, data[pos:pos + size]
        pos += size


def read_mcap(path, bag):
    schemas, channels = {}, {}

    def handle_record(opcode, body):
        if opcode == 0x03:  # schema
            (schema_id,) = struct.unpack_from("<H", body, 0)
            schemas[schema_id] = mcap_string(body, 2)[0]
        elif opcode == 0x04:  # channel
            channel_id, schema_id = struct.unpack_from("<HH", body, 0)
            topic = mcap_string(body, 4)[0]
            channels[channel_id] = topic
            bag.add_topic(topic, schemas.get(schema_id, ""))
        elif opcode == 0x05:  # message
            channel_id, _, log_time = struct.unpack_from("<HIQ", body, 0)
            if channel_id not in channels:
                raise BagError(f"{path}: message on undeclared channel {channel_id}")
            bag.add_message(channels[channel_id], log_time, body[22:])
        elif opcode == 0x06:  # chunk
            size, crc = struct.unpack_from("<QI", body, 16)
            compression, pos = mcap_string(body, 28)
            (length,) = struct.unpack_from("<Q", body, pos)
            data = body[pos + 8:pos + 8 + length]
            data = decompress(compression, data, size)
            if len(data) != size or (crc and zlib.crc32(data) != crc):
                raise BagError(f"{path}: corrupt MCAP chunk (size or CRC mismatch)")
            for inner in chunk_records(data):
                handle_record(*inner)

    try:
        with open(path, "rb") as handle:
            if handle.read(8) != MCAP_MAGIC:
                raise BagError(f"{path}: not an MCAP file")
            for record in file_records(handle, path):
                handle_record(*record)
    except struct.error as exc:
        raise BagError(f"{path}: corrupt MCAP record: {exc}")


READERS = {".db3": read_sqlite, ".mcap": read_mcap}


def inner_suffix(path):
    """Suffix of the data file, looking through a rosbag2 file compression suffix."""
    if path.suffix == ".zstd":
        return Path(path.stem).suffix
    return path.suffix


def unzstd(src, dest):
    """Stream-decompress a whole zstd file (rosbag2 file compression) to dest."""
    try:
        import zstandard
    except ImportError:
        zstandard = None
    try:
        if zstandard:
            with open(src, "rb") as fin, open(dest, "wb") as fout:
                zstandard.ZstdDecompressor().copy_stream(fin, fout)
            return
        done = subprocess.run(["zstd", "-d", "-q", "-f", "-o", str(dest), str(src)],
                              capture_output=True)
    except FileNotFoundError:
        raise BagError("zstd compressed bags need: pip install zstandard")
    except zstandard.ZstdError as exc:
        raise BagError(f"{src}: corrupt zstd file: {exc}")
    if done.returncode:
        raise BagError(f"{src}: corrupt zstd file")


def read_file(file, bag):
    suffix = inner_suffix(file)
    if file.suffix != ".zstd":
        return READERS[suffix](file, bag)
    with tempfile.TemporaryDirectory() as tmp:
        plain = Path(tmp) / file.stem
        unzstd(file, plain)
        READERS[suffix](plain, bag)


def read_bag(path, values=False):
    """Read a bag file, or a rosbag2 directory with split files."""
    path = Path(path)
    if not path.exists():
        raise BagError(f"{path}: no such file or directory")
    if path.is_dir():
        files = sorted(f for f in path.iterdir() if inner_suffix(f) in READERS)
    else:
        files = [path] if inner_suffix(path) in READERS else []
    if not files:
        raise BagError(f"{path}: no .db3 or .mcap data found")
    bag = Bag(values)
    for file in files:
        read_file(file, bag)
    return bag.finish()


def topic_stats(stamps):
    stats = {"count": len(stamps), "rate": None, "max_gap": None}
    if len(stamps) > 1 and stamps[-1] > stamps[0]:
        stats["rate"] = (len(stamps) - 1) / ((stamps[-1] - stamps[0]) * 1e-9)
        stats["max_gap"] = max(b - a for a, b in zip(stamps, stamps[1:])) * 1e-9
    return stats


def count_jumps(samples, max_translation, max_rotation_deg):
    jumps = []
    for (_, t0, q0), (time_ns, t1, q1) in zip(samples, samples[1:]):
        distance = math.dist(t0, t1)
        norm = math.hypot(*q0) * math.hypot(*q1)
        dot = abs(sum(a * b for a, b in zip(q0, q1))) / norm if norm else 1.0
        angle = math.degrees(2 * math.acos(min(1.0, dot)))
        if distance > max_translation or angle > max_rotation_deg:
            jumps.append({"time": time_ns * 1e-9, "distance": distance, "angle": angle})
    return jumps


def motion(samples):
    """Path length, and end pose as seen from the start pose (so the odometry origin does not matter)."""
    length = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(samples, samples[1:]))
    (_, x0, y0, yaw0), (_, x1, y1, yaw1) = samples[0], samples[-1]
    dx, dy = x1 - x0, y1 - y0
    c, s = math.cos(yaw0), math.sin(yaw0)
    return length, (c * dx + s * dy, c * dy - s * dx), yaw1 - yaw0


def value_checks(base, cand, check, wanted, distance_tol, pose_tol, yaw_tol, speed_tol, min_move=0.1):
    """What the robot did, against the baseline. Topics missing in the candidate are already reported."""
    found = False
    for topic in sorted(base.odom):
        if not wanted(topic):
            continue
        found = True
        if topic not in cand.odom:
            continue
        a_len, a_end, a_yaw = motion(base.odom[topic])
        b_len, b_end, b_yaw = motion(cand.odom[topic])
        ok = max(a_len, b_len) <= min_move or abs(b_len - a_len) <= distance_tol * a_len
        check("distance", topic, ok, f"travelled {a_len:.2f} -> {b_len:.2f} m")
        off = math.dist(a_end, b_end)
        turn = abs(math.degrees(math.remainder(b_yaw - a_yaw, math.tau)))
        check("final_pose", topic, off <= pose_tol and turn <= yaw_tol,
              f"ends {off:.2f} m and {turn:.1f} deg from the baseline end")
    for topic in sorted(base.cmd):
        if not wanted(topic):
            continue
        found = True
        if topic not in cand.cmd:
            continue
        a_v, a_w = map(max, zip(*base.cmd[topic]))
        b_v, b_w = map(max, zip(*cand.cmd[topic]))
        ok = b_v <= a_v * (1 + speed_tol) + 0.01 and b_w <= a_w * (1 + speed_tol) + 0.01
        check("speed", topic, ok, f"peak {a_v:.2f} -> {b_v:.2f} m/s, {a_w:.2f} -> {b_w:.2f} rad/s")
    if not found:
        raise BagError("--values found no Odometry or Twist messages in the baseline")


def compare(base, cand, rate_tol=0.1, count_tol=0.1, gap_factor=2.0, min_gap=0.05,
            jump_translation=0.5, jump_rotation=30.0, ignore=None, tolerance=None,
            values=False, distance_tol=0.2, pose_tol=0.25, yaw_tol=30.0, speed_tol=0.2):
    checks = []
    overrides = tolerance or {}

    def tolerances(topic):
        for pattern, fraction in overrides.items():
            if fnmatch.fnmatchcase(topic, pattern):
                return fraction, fraction
        return count_tol, rate_tol


    def check(name, subject, ok, detail, **numbers):
        entry = {"check": name, "subject": subject, "ok": ok, "detail": detail, **numbers}
        if not ok and name in HELP:
            entry["why"], entry["fix"] = HELP[name]
        checks.append(entry)

    def wanted(topic):
        return not (ignore and re.search(ignore, topic))

    topics = [t for t in sorted(base.stamps) if wanted(t)]
    if not any(base.stamps[t] for t in topics):
        raise BagError("baseline has no messages to compare against")

    for topic in topics:
        if not base.stamps[topic]:
            continue
        if not cand.stamps.get(topic):
            check("missing", topic, False, "no messages in candidate")
            continue
        if base.types[topic] != cand.types[topic]:
            check("type", topic, False, f"{base.types[topic]} -> {cand.types[topic]}")
        topic_count_tol, topic_rate_tol = tolerances(topic)
        a, b = topic_stats(base.stamps[topic]), topic_stats(cand.stamps[topic])
        change = (b["count"] - a["count"]) / a["count"]
        check("count", topic, abs(change) <= topic_count_tol,
              f"{a['count']} -> {b['count']} ({change:+.1%})", change=change, tol=topic_count_tol)
        if topic in STATIC_TOPICS or a["rate"] is None:
            continue
        if b["rate"] is None:
            check("rate", topic, False, f"{a['rate']:.2f} Hz -> not measurable")
            continue
        change = (b["rate"] - a["rate"]) / a["rate"]
        check("rate", topic, abs(change) <= topic_rate_tol,
              f"{a['rate']:.2f} -> {b['rate']:.2f} Hz ({change:+.1%})", change=change, tol=topic_rate_tol)
        limit = max(a["max_gap"] * gap_factor, min_gap)
        check("gap", topic, b["max_gap"] <= limit,
              f"max {a['max_gap']:.3f} -> {b['max_gap']:.3f} s (limit {limit:.3f} s)",
              value=b["max_gap"], limit=limit)

    for pair in sorted(set(base.tf) | set(cand.tf)):
        name = f"{pair[0]} -> {pair[1]}"
        if pair not in cand.tf:
            check("tf", name, False, "transform missing in candidate")
            continue
        before = count_jumps(base.tf.get(pair, []), jump_translation, jump_rotation)
        after = count_jumps(cand.tf[pair], jump_translation, jump_rotation)
        detail = f"jumps {len(before)} -> {len(after)}"
        if after:
            worst = max(after, key=lambda j: (j["distance"], j["angle"]))
            detail += f" (largest {worst['distance']:.2f} m, {worst['angle']:.1f} deg)"
        check("tf_jump", name, len(after) <= len(before), detail)

    if values:
        value_checks(base, cand, check, wanted, distance_tol, pose_tol, yaw_tol, speed_tol)

    new = sorted(t for t in cand.stamps if wanted(t) and cand.stamps[t] and not base.stamps.get(t))
    return {"passed": all(c["ok"] for c in checks), "checks": checks, "new_topics": new}


def parse_tolerance(text):
    topic, sep, percent = text.rpartition("=")
    try:
        value = float(percent)
    except ValueError:
        value = -1.0
    if not sep or not topic or value < 0:
        raise argparse.ArgumentTypeError(f"expected TOPIC=PERCENT, got '{text}'")
    return topic, value / 100


def format_report(report, verbose=False):
    lines = []
    for c in report["checks"]:
        if verbose or not c["ok"]:
            status = "ok  " if c["ok"] else "FAIL"
            lines.append(f"{status} {c['check']:<8} {c['subject']}: {c['detail']}")
            if "why" in c:
                lines += [f"     why: {c['why']}", f"     fix: {c['fix']}"]
    for topic in report["new_topics"]:
        lines.append(f"note new      {topic}: not in baseline")
    failed = sum(not c["ok"] for c in report["checks"])
    verdict = "PASS" if report["passed"] else "FAIL"
    lines.append(f"{verdict}: {failed} of {len(report['checks'])} checks failed")
    return "\n".join(lines)


HTML_STYLE = """
:root{color-scheme:light;--surface:#fcfcfb;--page:#f9f9f7;--ink:#0b0b0b;--ink2:#52514e;--muted:#898781;
--grid:#e1e0d9;--axis:#c3c2b7;--series:#2a78d6;--critical:#d03b3b;--good-text:#006300;--band:rgba(11,11,11,.07)}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])){color-scheme:dark;--surface:#1a1a19;--page:#0d0d0d;
--ink:#f0efec;--ink2:#c3c2b7;--grid:#2c2c2a;--axis:#383835;--series:#3987e5;--critical:#e66767;--good-text:#0ca30c;--band:rgba(255,255,255,.08)}}
:root[data-theme="dark"]{color-scheme:dark;--surface:#1a1a19;--page:#0d0d0d;--ink:#f0efec;--ink2:#c3c2b7;--grid:#2c2c2a;
--axis:#383835;--series:#3987e5;--critical:#e66767;--good-text:#0ca30c;--band:rgba(255,255,255,.08)}
*{box-sizing:border-box}body{margin:0;background:var(--page);color:var(--ink);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:920px;margin:0 auto;padding:24px 16px 48px}
h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:0 0 2px}
.card{background:var(--surface);border:1px solid var(--grid);border-radius:10px;padding:16px;margin:16px 0}
.sub{color:var(--ink2);margin:0 0 12px;font-size:13px}
.banner{display:flex;gap:10px;align-items:center;font-size:18px;font-weight:600}
.icon{display:inline-flex;width:26px;height:26px;border-radius:50%;align-items:center;justify-content:center;font-size:15px;color:#fff;background:var(--critical)}
.icon.ok{background:#0ca30c}
.row{display:grid;grid-template-columns:minmax(120px,210px) 1fr minmax(120px,170px);gap:10px;align-items:center;padding:4px 0;border-top:1px solid var(--grid)}
.row:first-of-type{border-top:0}
.name{overflow:hidden;text-overflow:ellipsis;white-space:nowrap;font-size:13px}
.track{position:relative;height:16px}
.band{position:absolute;top:0;bottom:0;background:var(--band)}
.zero,.lim{position:absolute;top:-2px;bottom:-2px;width:2px;background:var(--axis)}
.lim{background:var(--ink2)}
.bar{position:absolute;top:3px;height:10px;background:var(--series);border-radius:0 4px 4px 0}
.bar.neg{border-radius:4px 0 0 4px}.bar.gap{border-radius:0 4px 4px 0}
.bar.fail{background:var(--critical)}
.val{font-size:12px;color:var(--ink);white-space:nowrap}.val b{color:var(--critical)}
.tag{font-weight:600;color:var(--good-text)}.tag.fail{color:var(--critical)}
.finding{border-top:1px solid var(--grid);padding:10px 0}.finding:first-of-type{border-top:0}
.finding code{font-size:12px;background:var(--band);padding:1px 5px;border-radius:4px}
.why,.fix{margin:2px 0 0;color:var(--ink2);font-size:13px}.fix b,.why b{color:var(--ink)}
table{border-collapse:collapse;width:100%;font-size:12px}th,td{text-align:left;padding:4px 8px;border-top:1px solid var(--grid)}
summary{cursor:pointer;color:var(--ink2)}
@media (max-width:560px){.row{grid-template-columns:1fr;gap:2px}}
"""


def html_report(report, title="bag_diff report"):
    """The report as one self-contained HTML page: change-versus-baseline bars with the allowed band,
    gap-versus-limit bars, each failure with its why and fix, and a table of every check."""
    esc = html.escape
    checks = report["checks"]
    failed = [c for c in checks if not c["ok"]]
    parts = [f'<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
             f"<title>{esc(title)}</title><style>{HTML_STYLE}</style></head><body><main><h1>{esc(title)}</h1>"]
    mark, word = ("✓", "PASS") if report["passed"] else ("✕", "FAIL")
    parts.append(f'<div class="card"><div class="banner"><span class="icon{" ok" if report["passed"] else ""}" aria-hidden="true">{mark}</span>'
                 f"<span>{word}: {len(failed)} of {len(checks)} checks failed</span></div>")
    if report["new_topics"]:
        parts.append(f'<p class="sub">New in the candidate, not in the baseline: {esc(", ".join(report["new_topics"]))}</p>')
    parts.append("</div>")

    def change_panel(kind, heading, note):
        rows = sorted((c for c in checks if c["check"] == kind and "change" in c), key=lambda c: (c["ok"], -abs(c["change"])))
        if not rows:
            return
        span = max([0.25] + [min(abs(c["change"]), 1.0) for c in rows] + [c["tol"] * 1.3 for c in rows])
        parts.append(f'<section class="card"><h2>{heading}</h2><p class="sub">{note} Bars are capped at ±100%; the printed value is exact.</p>')
        for c in rows:
            shown = max(-1.0, min(1.0, c["change"]))
            width = abs(shown) / span * 50
            left = 50 if shown >= 0 else 50 - width
            band = c["tol"] / span * 50
            cls = ("bar" + (" neg" if shown < 0 else "") + ("" if c["ok"] else " fail"))
            tag = '<span class="tag">✓ ok</span>' if c["ok"] else '<span class="tag fail">✕ fail</span>'
            parts.append(
                f'<div class="row" title="{esc(c["subject"])}: {esc(c["detail"])}"><div class="name">{esc(c["subject"])}</div>'
                f'<div class="track"><div class="band" style="left:{50 - band:.2f}%;width:{2 * band:.2f}%"></div><div class="zero" style="left:50%"></div>'
                f'<div class="{cls}" style="left:{left:.2f}%;width:{max(width, 0.4):.2f}%"></div></div>'
                f'<div class="val">{c["change"]:+.1%} {tag}</div></div>')
        parts.append("</section>")

    change_panel("count", "Message count versus baseline", "Shaded band = allowed change; the line is the baseline.")
    change_panel("rate", "Publish rate versus baseline", "Shaded band = allowed change; the line is the baseline.")

    def gap_ratio(c):
        return c["value"] / c["limit"] if c["limit"] else (math.inf if c["value"] > 0 else 0.0)

    gaps = sorted((c for c in checks if c["check"] == "gap" and "value" in c), key=lambda c: (c["ok"], -gap_ratio(c)))
    if gaps:
        top = min(4.0, max(1.25, max(gap_ratio(c) for c in gaps)))
        parts.append('<section class="card"><h2>Longest silence versus its limit</h2><p class="sub">The dark line is the limit for that topic; a bar past it is a stall or dropout.</p>')
        for c in gaps:
            ratio = gap_ratio(c)
            cls = "bar gap" + ("" if c["ok"] else " fail")
            tag = '<span class="tag">✓ ok</span>' if c["ok"] else '<span class="tag fail">✕ fail</span>'
            parts.append(
                f'<div class="row" title="{esc(c["subject"])}: {esc(c["detail"])}"><div class="name">{esc(c["subject"])}</div>'
                f'<div class="track"><div class="{cls}" style="left:0;width:{max(min(ratio, top) / top * 100, 0.4):.2f}%"></div>'
                f'<div class="lim" style="left:{1 / top * 100:.2f}%"></div></div>'
                f'<div class="val">{c["value"]:.3f} s of {c["limit"]:.3f} s {tag}</div></div>')
        parts.append("</section>")

    if failed:
        parts.append('<section class="card"><h2>What failed, why it matters, how to fix it</h2>')
        for c in failed:
            parts.append(f'<div class="finding"><div><code>{esc(c["check"])}</code> <b>{esc(str(c["subject"]))}</b>: {esc(c["detail"])}</div>')
            if "why" in c:
                parts.append(f'<p class="why"><b>Why:</b> {esc(c["why"])}</p><p class="fix"><b>Fix:</b> {esc(c["fix"])}</p>')
            parts.append("</div>")
        parts.append("</section>")

    parts.append('<section class="card"><details><summary>Table of every check</summary><table><tr><th>Result</th><th>Check</th><th>Subject</th><th>Detail</th></tr>')
    for c in checks:
        parts.append(f'<tr><td>{"✓ ok" if c["ok"] else "✕ fail"}</td><td>{esc(c["check"])}</td><td>{esc(str(c["subject"]))}</td><td>{esc(c["detail"])}</td></tr>')
    parts.append("</table></details></section></main></body></html>")
    return "".join(parts)


SERVE_PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>bag_diff</title><style>""" + HTML_STYLE + """
.grid{display:grid;grid-template-columns:minmax(260px,340px) 1fr;gap:16px;align-items:start}
@media (max-width:760px){.grid{grid-template-columns:1fr}}
.crumb{font-size:12px;color:var(--ink2);word-break:break-all;margin:0 0 8px}
.item{display:flex;gap:6px;align-items:center;padding:5px 0;border-top:1px solid var(--grid)}
.item:first-child{border-top:0}.item .n{flex:1;overflow:hidden;text-overflow:ellipsis;white-space:nowrap;cursor:pointer}
button{font:inherit;border:1px solid var(--axis);background:var(--surface);color:var(--ink);border-radius:6px;padding:3px 9px;cursor:pointer}
button.on{background:var(--series);color:#fff;border-color:var(--series)}button.go{background:var(--series);color:#fff;border-color:var(--series);padding:7px 16px;font-weight:600}
button:disabled{opacity:.45;cursor:default}
.slot{font-size:13px;margin:4px 0;word-break:break-all}.slot b{display:inline-block;width:78px}
iframe{width:100%;height:78vh;border:1px solid var(--grid);border-radius:10px;background:var(--surface)}
.msg{color:var(--critical);font-size:13px}
</style></head><body><main><h1>bag_diff</h1><p class="sub">Click a folder to open it. Mark one bag as the baseline and one as the candidate, then compare. Runs only on this computer.</p>
<div class="grid"><div class="card"><div class="crumb" id="crumb"></div><div id="list"></div></div>
<div><div class="card"><div class="slot"><b>Baseline</b><span id="sb">none chosen</span></div><div class="slot"><b>Candidate</b><span id="sc">none chosen</span></div>
<p style="margin:10px 0 0"><button class="go" id="go" disabled>Compare</button> <span class="msg" id="msg"></span></p></div>
<iframe id="out" title="report" hidden></iframe></div></div></main>
<script>
let cur="",base=null,cand=null;const $=i=>document.getElementById(i);
function esc(t){return t.replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
async function ls(p){const r=await fetch("/api/ls?path="+encodeURIComponent(p));const d=await r.json();if(d.error){$("msg").textContent=d.error;return}
cur=d.path;$("crumb").textContent=d.root+(d.path?"/"+d.path:"");let h="";
if(d.path)h+='<div class="item"><span class="n" data-d="'+esc(d.parent)+'">⬑ up</span></div>';
d.entries.forEach(e=>{const rel=(d.path?d.path+"/":"")+e.name;
if(e.bag)h+='<div class="item"><span class="n" title="'+esc(rel)+'">▣ '+esc(e.name)+'</span><button data-b="'+esc(rel)+'">Baseline</button><button data-c="'+esc(rel)+'">Candidate</button></div>';
else h+='<div class="item"><span class="n" data-d="'+esc(rel)+'">▸ '+esc(e.name)+'</span></div>'});
if(!d.entries.length)h+='<p class="sub">Nothing here.</p>';$("list").innerHTML=h;paint()}
function paint(){$("sb").textContent=base||"none chosen";$("sc").textContent=cand||"none chosen";$("go").disabled=!(base&&cand);
document.querySelectorAll("[data-b]").forEach(b=>b.classList.toggle("on",b.dataset.b===base));
document.querySelectorAll("[data-c]").forEach(b=>b.classList.toggle("on",b.dataset.c===cand))}
$("list").addEventListener("click",e=>{const t=e.target;if(t.dataset.d!==undefined)ls(t.dataset.d);else if(t.dataset.b){base=t.dataset.b;paint()}else if(t.dataset.c){cand=t.dataset.c;paint()}});
$("go").onclick=async()=>{$("msg").textContent="Comparing...";$("go").disabled=true;
const r=await fetch("/api/compare",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({baseline:base,candidate:cand})});
const d=await r.json();$("go").disabled=false;if(d.error){$("msg").textContent=d.error;return}$("msg").textContent="";$("out").hidden=false;$("out").srcdoc=d.html};
ls("");
</script></body></html>"""


def is_bag(path):
    if path.is_dir():
        return (path / "metadata.yaml").exists() or any(path.glob("*.db3")) or any(path.glob("*.mcap"))
    return path.suffix in (".db3", ".mcap")


def make_server(root, port):
    """The local page's server: browse folders under root, click a baseline and a candidate bag, see the report.
    It listens on 127.0.0.1 only, never leaves root, and rejects requests whose Host is not localhost."""
    import http.server
    import urllib.parse
    root = Path(root).resolve()

    def inside(rel):
        path = (root / rel).resolve()
        if path != root and root not in path.parents:
            raise BagError("that path is outside the folder bag_diff was started in")
        return path

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, body, kind):
            data = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def local(self):
            host = (self.headers.get("Host") or "").rsplit(":", 1)[0]
            if host not in ("127.0.0.1", "localhost"):
                self.reply(403, json.dumps({"error": "forbidden host"}), "application/json")
                return False
            return True

        def do_GET(self):
            if not self.local():
                return
            url = urllib.parse.urlparse(self.path)
            if url.path == "/":
                return self.reply(200, SERVE_PAGE, "text/html")
            if url.path != "/api/ls":
                return self.reply(404, json.dumps({"error": "not found"}), "application/json")
            try:
                rel = urllib.parse.parse_qs(url.query).get("path", [""])[0]
                folder = inside(rel)
                if not folder.is_dir():
                    raise BagError("not a folder")
                entries = []
                for item in sorted(folder.iterdir(), key=lambda p: (not p.is_dir(), p.name.lower())):
                    if item.name.startswith("."):
                        continue
                    if is_bag(item):
                        entries.append({"name": item.name, "bag": True})
                    elif item.is_dir():
                        entries.append({"name": item.name, "bag": False})
                parent = str(folder.parent.relative_to(root)) if folder != root else ""
                self.reply(200, json.dumps({"root": root.name, "path": "" if folder == root else str(folder.relative_to(root)),
                                            "parent": "" if parent == "." else parent, "entries": entries}), "application/json")
            except (BagError, OSError, ValueError, TypeError) as exc:
                self.reply(200, json.dumps({"error": str(exc)}), "application/json")

        def do_POST(self):
            kind = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            if not self.local() or self.path != "/api/compare" or kind != "application/json":
                return self.reply(403, json.dumps({"error": "forbidden"}), "application/json")
            try:
                size = int(self.headers.get("Content-Length") or 0)
                if not 0 <= size <= 10000:
                    raise BagError("request too large")
                body = json.loads(self.rfile.read(size) or b"{}")
                if not isinstance(body, dict) or not all(isinstance(body.get(k), str) for k in ("baseline", "candidate")):
                    raise ValueError("send JSON with string fields baseline and candidate")
                base, cand = read_bag(inside(body["baseline"])), read_bag(inside(body["candidate"]))
                report = compare(base, cand)
                self.reply(200, json.dumps({"html": html_report(report, "bag_diff: %s vs %s" % (body["baseline"], body["candidate"]))}), "application/json")
            except (BagError, OSError, KeyError, ValueError, TypeError) as exc:
                self.reply(200, json.dumps({"error": f"{exc}. {HINT}" if isinstance(exc, BagError) else str(exc)}), "application/json")
            except Exception as exc:
                self.reply(200, json.dumps({"error": f"unexpected error: {type(exc).__name__}: {exc}"}), "application/json")

    return http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler), root


def serve(root, port, open_browser=True):
    import threading
    server, root = make_server(root, port)
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"bag_diff is serving {root} at {url}  (Ctrl+C to stop)")
    if open_browser:
        threading.Timer(0.5, lambda: __import__("webbrowser").open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


def rate_csv(base, cand, bin_s=1.0, ignore=None):
    """Message rate over time for every topic, baseline and candidate side by side, as CSV text.

    One row per bin of `bin_s` seconds; time is seconds from each bag's own first message, so two runs line up.
    Columns: time, then <topic>/baseline_hz and <topic>/candidate_hz. Open it in PlotJuggler (File > Import data,
    pick the `time` column) or any spreadsheet; a rate that sags in the candidate is the regression."""
    import io
    skip = re.compile(ignore) if ignore else None
    topics = sorted(t for t in set(base.stamps) | set(cand.stamps) if not (skip and skip.search(t)))
    starts = {id(b): min((s[0] for s in b.stamps.values() if s), default=0) for b in (base, cand)}
    spans = [(max(s) - starts[id(b)]) / 1e9 for b in (base, cand) for s in b.stamps.values() if s]
    bins = int(max(spans, default=0) // bin_s) + 1

    def counts(bag, topic):
        out = [0] * bins
        for ns in bag.stamps.get(topic, ()):
            out[min(int((ns - starts[id(bag)]) / 1e9 // bin_s), bins - 1)] += 1
        return out

    columns = [(f"{t}/{name}_hz", counts(bag, t)) for t in topics for name, bag in (("baseline", base), ("candidate", cand))]
    out = io.StringIO()
    out.write(",".join(["time"] + [c[0] for c in columns]) + "\n")
    for i in range(bins):
        out.write(",".join([f"{i * bin_s:g}"] + [f"{c[1][i] / bin_s:g}" for c in columns]) + "\n")
    return out.getvalue()


def junit_xml(report):
    """The report as JUnit XML: one test case per check, so CI shows each failed check on its own."""
    import xml.etree.ElementTree as ET
    checks = report["checks"]
    failed = sum(not c["ok"] for c in checks)
    suite = ET.Element("testsuite", name="bag_diff", tests=str(len(checks)), failures=str(failed))
    for c in checks:
        case = ET.SubElement(suite, "testcase", classname=c["check"], name=str(c["subject"]))
        if not c["ok"]:
            fail = ET.SubElement(case, "failure", message=c["detail"])
            fail.text = f"{c['check']} {c['subject']}: {c['detail']}"
            if "why" in c:
                fail.text += f"\nwhy: {c['why']}\nfix: {c['fix']}"
    return ET.tostring(suite, encoding="unicode", xml_declaration=False)


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="bag_diff", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""examples:
  bag_diff --demo                          try it without any bag, on built-in sample bags
  bag_diff golden/nav.mcap new/nav.mcap    compare a known-good bag with a new one
  bag_diff a.db3 b.db3 --junit r.xml       also write a JUnit report for CI
  bag_diff a.db3 b.db3 --html r.html       also write a visual HTML report
  bag_diff --serve ~/bags                  click-pick two bags in a local web page

exit codes: 0 pass, 1 regression found, 2 a bag could not be read or compared""")
    parser.add_argument("baseline", nargs="?", help="known-good bag (directory, .db3 or .mcap)")
    parser.add_argument("candidate", nargs="?", help="bag to check")
    parser.add_argument("--demo", action="store_true", help="compare built-in sample bags (no bag or ROS needed)")
    parser.add_argument("--rate-tol", type=float, default=0.1, help="allowed rate change, fraction")
    parser.add_argument("--count-tol", type=float, default=0.1, help="allowed count change, fraction")
    parser.add_argument("--gap-factor", type=float, default=2.0, help="allowed max-gap growth")
    parser.add_argument("--min-gap", type=float, default=0.05, help="gaps up to this many s always pass")
    parser.add_argument("--jump-translation", type=float, default=0.5, help="TF jump threshold, m")
    parser.add_argument("--jump-rotation", type=float, default=30.0, help="TF jump threshold, deg")
    parser.add_argument("--values", action="store_true",
                        help="also compare what the robot did: distance travelled, final pose and peak commanded speed")
    parser.add_argument("--distance-tol", type=float, default=0.2, help="with --values: allowed path length change, fraction")
    parser.add_argument("--pose-tol", type=float, default=0.25, help="with --values: allowed final position difference, m")
    parser.add_argument("--yaw-tol", type=float, default=30.0, help="with --values: allowed final heading difference, deg")
    parser.add_argument("--speed-tol", type=float, default=0.2, help="with --values: allowed peak speed increase, fraction")
    parser.add_argument("--tolerance", metavar="TOPIC=PERCENT", action="append", type=parse_tolerance,
                        default=[], help="count and rate tolerance for one topic (glob ok), repeatable")
    parser.add_argument("--ignore", metavar="REGEX", help="skip topics matching this")
    parser.add_argument("--json", action="store_true", help="print the report as JSON")
    parser.add_argument("--serve", nargs="?", const=".", metavar="FOLDER",
                        help="open a local web page to click-pick two bags under FOLDER (default: here) and see the report")
    parser.add_argument("--port", type=int, default=8765, help="port for --serve (default 8765, 0 picks a free one)")
    parser.add_argument("--html", metavar="FILE", help="also write a self-contained HTML report with charts to FILE")
    parser.add_argument("--csv", metavar="FILE",
                        help="also write message rate over time per topic, baseline and candidate, as CSV (opens in PlotJuggler)")
    parser.add_argument("--csv-bin", type=float, default=1.0, metavar="SECONDS", help="bin length for --csv (default 1)")
    parser.add_argument("--junit", metavar="FILE", help="also write the report as JUnit XML to FILE")
    parser.add_argument("-v", "--verbose", action="store_true", help="also list passing checks")
    args = vars(parser.parse_args(argv))
    demo, serving, port = args.pop("demo"), args.pop("serve"), args.pop("port")
    if serving is not None:
        if demo or args["baseline"] or args["candidate"]:
            parser.error("--serve takes a folder only, no bag arguments")
        if not Path(serving).is_dir():
            print(f"error: {serving} is not a folder", file=sys.stderr)
            return 2
        return serve(serving, port)
    if demo and args["values"]:
        parser.error("--values needs real bags: the demo bags carry no odometry or velocity data")
    if demo == bool(args["baseline"] or args["candidate"]):
        parser.error("give a baseline and a candidate bag, or --demo and nothing else")
    if not demo and not (args["baseline"] and args["candidate"]):
        parser.error("both a baseline and a candidate bag are needed")
    args["tolerance"] = dict(args["tolerance"])
    as_json, verbose, junit, html_out = args.pop("json"), args.pop("verbose"), args.pop("junit"), args.pop("html")
    csv_out, csv_bin = args.pop("csv"), args.pop("csv_bin")
    if csv_bin <= 0:
        parser.error("--csv-bin must be above zero")
    try:
        if demo:
            import tempfile
            import make_samples
            with tempfile.TemporaryDirectory() as tmp:
                make_samples.write_mcap(Path(tmp) / "baseline.mcap", make_samples.messages())
                make_samples.write_sqlite(Path(tmp) / "regressed.db3", make_samples.messages(regressed=True))
                base, cand = read_bag(Path(tmp) / "baseline.mcap"), read_bag(Path(tmp) / "regressed.db3")
            args.pop("baseline"), args.pop("candidate")
        else:
            base = read_bag(args.pop("baseline"), args["values"])
            cand = read_bag(args.pop("candidate"), args["values"])
        report = compare(base, cand, **args)
        csv_text = rate_csv(base, cand, csv_bin, args.get("ignore")) if csv_out else None
    except (BagError, OSError, re.error) as exc:
        print(f"error: {exc}", file=sys.stderr)
        if not isinstance(exc, re.error):
            print(f"hint: {HINT}", file=sys.stderr)
        return 2
    if junit:
        try:
            with open(junit, "w", encoding="utf-8") as handle:
                handle.write('<?xml version="1.0" encoding="UTF-8"?>\n' + junit_xml(report) + "\n")
        except OSError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
    if csv_out:
        try:
            with open(csv_out, "w", encoding="utf-8", newline="") as handle:
                handle.write(csv_text)
        except OSError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
    if html_out:
        try:
            with open(html_out, "w", encoding="utf-8") as handle:
                handle.write(html_report(report))
        except OSError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
    print(json.dumps(report, indent=2) if as_json else format_report(report, verbose))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
