#!/usr/bin/env python3
"""Regression diff for two rosbag2 recordings (sqlite3 or MCAP)."""

import argparse
import fnmatch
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
}


class Bag:
    def __init__(self):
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

    def finish(self):
        for stamps in self.stamps.values():
            stamps.sort()
        for samples in self.tf.values():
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


def read_sqlite(path, bag):
    try:
        db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
        try:
            topics = {}
            for tid, name, type_name in db.execute("SELECT id, name, type FROM topics"):
                topics[tid] = name
                bag.add_topic(name, type_name)
            # Payloads are only loaded for TF, to keep memory low on big bags.
            query = (
                "SELECT m.topic_id, m.timestamp, CASE WHEN t.type = ? THEN m.data END "
                "FROM messages m JOIN topics t ON t.id = m.topic_id"
            )
            for tid, time_ns, data in db.execute(query, (TF_TYPE,)):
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


def read_bag(path):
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
    bag = Bag()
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


def compare(base, cand, rate_tol=0.1, count_tol=0.1, gap_factor=2.0, min_gap=0.05,
            jump_translation=0.5, jump_rotation=30.0, ignore=None, tolerance=None):
    checks = []
    overrides = tolerance or {}

    def tolerances(topic):
        for pattern, fraction in overrides.items():
            if fnmatch.fnmatchcase(topic, pattern):
                return fraction, fraction
        return count_tol, rate_tol


    def check(name, subject, ok, detail):
        entry = {"check": name, "subject": subject, "ok": ok, "detail": detail}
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
              f"{a['count']} -> {b['count']} ({change:+.1%})")
        if topic in STATIC_TOPICS or a["rate"] is None:
            continue
        if b["rate"] is None:
            check("rate", topic, False, f"{a['rate']:.2f} Hz -> not measurable")
            continue
        change = (b["rate"] - a["rate"]) / a["rate"]
        check("rate", topic, abs(change) <= topic_rate_tol,
              f"{a['rate']:.2f} -> {b['rate']:.2f} Hz ({change:+.1%})")
        limit = max(a["max_gap"] * gap_factor, min_gap)
        check("gap", topic, b["max_gap"] <= limit,
              f"max {a['max_gap']:.3f} -> {b['max_gap']:.3f} s (limit {limit:.3f} s)")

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
    parser.add_argument("--tolerance", metavar="TOPIC=PERCENT", action="append", type=parse_tolerance,
                        default=[], help="count and rate tolerance for one topic (glob ok), repeatable")
    parser.add_argument("--ignore", metavar="REGEX", help="skip topics matching this")
    parser.add_argument("--json", action="store_true", help="print the report as JSON")
    parser.add_argument("--junit", metavar="FILE", help="also write the report as JUnit XML to FILE")
    parser.add_argument("-v", "--verbose", action="store_true", help="also list passing checks")
    args = vars(parser.parse_args(argv))
    demo = args.pop("demo")
    if demo == bool(args["baseline"] or args["candidate"]):
        parser.error("give a baseline and a candidate bag, or --demo and nothing else")
    if not demo and not (args["baseline"] and args["candidate"]):
        parser.error("both a baseline and a candidate bag are needed")
    args["tolerance"] = dict(args["tolerance"])
    as_json, verbose, junit = args.pop("json"), args.pop("verbose"), args.pop("junit")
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
            base = read_bag(args.pop("baseline"))
            cand = read_bag(args.pop("candidate"))
        report = compare(base, cand, **args)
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
    print(json.dumps(report, indent=2) if as_json else format_report(report, verbose))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
