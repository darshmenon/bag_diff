import json
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import pytest

import bag_diff
import make_samples as samples

HERE = Path(__file__).parent
BASE = HERE / "samples" / "baseline.mcap"
BAD = HERE / "samples" / "regressed.db3"


def failures(report):
    return {(c["check"], c["subject"]) for c in report["checks"] if not c["ok"]}


def test_identical_bags_pass(capsys):
    assert bag_diff.main([str(BASE), str(BASE)]) == 0
    assert "PASS: 0 of" in capsys.readouterr().out


def test_regressions_are_reported(capsys):
    assert bag_diff.main([str(BASE), str(BAD), "--json"]) == 1
    report = json.loads(capsys.readouterr().out)
    assert failures(report) == {
        ("missing", "/cmd_vel"),
        ("count", "/scan"),
        ("rate", "/scan"),
        ("gap", "/scan"),
        ("tf_jump", "map -> odom"),
    }


@pytest.mark.parametrize("writer,name", [
    (samples.write_sqlite, "a.db3"),
    (samples.write_mcap, "a.mcap"),
    (lambda p, m: samples.write_mcap(p, m, chunked=True), "c.mcap"),
])
def test_formats_read_the_same(tmp_path, writer, name):
    writer(tmp_path / name, samples.messages(regressed=True))
    got, want = bag_diff.read_bag(tmp_path / name), bag_diff.read_bag(BAD)
    assert got.stamps == want.stamps
    assert got.tf == want.tf


def compressor(name):
    if not shutil.which(name):
        pytest.skip(f"{name} command not installed")
    return lambda data: subprocess.run(
        [name, "-q", "-c"], input=data, capture_output=True, check=True).stdout


@pytest.mark.parametrize("name", ["zstd", "lz4"])
@pytest.mark.parametrize("use_cli", [False, True])
def test_compressed_chunks(tmp_path, monkeypatch, name, use_cli):
    path = tmp_path / "z.mcap"
    samples.write_mcap(path, samples.messages(True), True, name, compressor(name))
    if use_cli:  # hide the Python packages to force the command line fallback
        for module in ("zstandard", "lz4", "lz4.frame"):
            monkeypatch.setitem(sys.modules, module, None)
    got, want = bag_diff.read_bag(path), bag_diff.read_bag(BAD)
    assert got.stamps == want.stamps
    assert got.tf == want.tf


@pytest.mark.parametrize("name", ["zstd", "lz4"])
def test_corrupt_chunk_is_an_error(tmp_path, name):
    compress = compressor(name)
    path = tmp_path / "bad.mcap"
    for broken in (lambda d: compress(d)[:-20], lambda d: compress(d[:-1] + b"x")):
        samples.write_mcap(path, samples.messages(), True, name, broken)
        with pytest.raises(bag_diff.BagError):
            bag_diff.read_bag(path)


def test_split_bag_directory(tmp_path):
    msgs = samples.messages()
    samples.write_mcap(tmp_path / "bag_0.mcap", msgs[:300])
    samples.write_mcap(tmp_path / "bag_1.mcap", msgs[300:])
    assert bag_diff.compare(bag_diff.read_bag(BASE), bag_diff.read_bag(tmp_path))["passed"]


def test_rotation_jump():
    same = (0, (0, 0, 0), (0, 0, 0, 1))
    flipped_sign = (1, (0, 0, 0), (0, 0, 0, -1))
    turned = (2, (0, 0, 0), (0, 0, 1, 0))
    assert len(bag_diff.count_jumps([same, flipped_sign, turned], 0.5, 30)) == 1


def test_ignore_and_new_topics():
    base, bad = bag_diff.read_bag(BASE), bag_diff.read_bag(BAD)
    report = bag_diff.compare(base, bad, ignore="scan|cmd_vel")
    assert failures(report) == {("tf_jump", "map -> odom")}
    assert bag_diff.compare(bad, base)["new_topics"] == ["/cmd_vel"]


def test_unreadable_input_is_an_error_not_a_pass(tmp_path):
    cut = tmp_path / "cut.mcap"
    cut.write_bytes(BASE.read_bytes()[:500])
    junk = tmp_path / "junk.db3"
    junk.write_text("not a database")
    for path in (cut, junk, tmp_path / "nope.mcap"):
        assert bag_diff.main([str(BASE), str(path)]) == 2
    assert bag_diff.main([str(BASE), str(BASE), "--ignore", "."]) == 2


def zstd_file(src, dest):
    if not shutil.which("zstd"):
        pytest.skip("zstd command not installed")
    dest.write_bytes(subprocess.run(
        ["zstd", "-q", "-c", str(src)], capture_output=True, check=True).stdout)


@pytest.mark.parametrize("use_cli", [False, True])
@pytest.mark.parametrize("writer,name", [
    (samples.write_sqlite, "a.db3"),
    (samples.write_mcap, "a.mcap"),
])
def test_file_compressed_bags(tmp_path, monkeypatch, use_cli, writer, name):
    if use_cli:
        monkeypatch.setitem(sys.modules, "zstandard", None)
    plain = tmp_path / name
    writer(plain, samples.messages(regressed=True))
    bag_dir = tmp_path / "bag"
    bag_dir.mkdir()
    zstd_file(plain, bag_dir / (name + ".zstd"))
    want = bag_diff.read_bag(BAD)
    for path in (bag_dir, bag_dir / (name + ".zstd")):
        got = bag_diff.read_bag(path)
        assert got.stamps == want.stamps
        assert got.tf == want.tf


def test_corrupt_file_compression_is_an_error(tmp_path):
    plain = tmp_path / "a.db3"
    samples.write_sqlite(plain, samples.messages())
    packed = tmp_path / "a.db3.zstd"
    zstd_file(plain, packed)
    packed.write_bytes(packed.read_bytes()[:-30])
    assert bag_diff.main([str(BASE), str(packed)]) == 2


def test_per_topic_tolerance():
    base, bad = bag_diff.read_bag(BASE), bag_diff.read_bag(BAD)
    plain = failures(bag_diff.compare(base, bad))
    assert ("count", "/scan") in plain
    loose = failures(bag_diff.compare(base, bad, tolerance={"/scan": 0.5}))
    assert ("count", "/scan") not in loose and ("rate", "/scan") not in loose
    assert ("gap", "/scan") in loose
    glob = failures(bag_diff.compare(base, bad, tolerance={"/sc*": 0.5}))
    assert ("count", "/scan") not in glob
    tight = failures(bag_diff.compare(base, base, tolerance={"/scan": 0.0}))
    assert not tight


def test_tolerance_option(capsys):
    args = [str(BASE), str(BAD), "--json"]
    assert bag_diff.main(args + ["--tolerance", "/scan=50"]) == 1
    report = json.loads(capsys.readouterr().out)
    assert ("count", "/scan") not in failures(report)
    for bad_value in ("/scan", "=5", "/scan=abc", "/scan=-1"):
        with pytest.raises(SystemExit):
            bag_diff.main(args + ["--tolerance", bad_value])


def test_junit_file_has_one_case_per_check(tmp_path, capsys):
    import xml.etree.ElementTree as ET
    out = tmp_path / "r.xml"
    assert bag_diff.main([str(BASE), str(BAD), "--junit", str(out)]) == 1
    capsys.readouterr()
    suite = ET.parse(out).getroot()
    cases = suite.findall("testcase")
    assert suite.tag == "testsuite" and int(suite.get("tests")) == len(cases)
    failed = {(c.get("classname"), c.get("name")) for c in cases if c.find("failure") is not None}
    assert ("missing", "/cmd_vel") in failed
    assert int(suite.get("failures")) == len(failed)


def test_junit_for_a_passing_run_has_no_failures(tmp_path, capsys):
    import xml.etree.ElementTree as ET
    out = tmp_path / "r.xml"
    assert bag_diff.main([str(BASE), str(BASE), "--junit", str(out)]) == 0
    capsys.readouterr()
    assert ET.parse(out).getroot().get("failures") == "0"


def test_junit_write_error_is_exit_2(tmp_path, capsys):
    assert bag_diff.main([str(BASE), str(BASE), "--junit", str(tmp_path / "missing_dir" / "r.xml")]) == 2
    assert "error:" in capsys.readouterr().err


def test_demo_needs_no_files(capsys):
    assert bag_diff.main(["--demo"]) == 1
    out = capsys.readouterr().out
    assert "FAIL missing  /cmd_vel" in out and "5 of 12 checks failed" in out


def test_demo_cannot_be_mixed_with_bags():
    with pytest.raises(SystemExit):
        bag_diff.main(["--demo", str(BASE), str(BAD)])
    with pytest.raises(SystemExit):
        bag_diff.main([str(BASE)])
    with pytest.raises(SystemExit):
        bag_diff.main([])


def test_every_failed_check_says_why_and_how_to_fix(capsys):
    assert bag_diff.main([str(BASE), str(BAD), "--json"]) == 1
    report = json.loads(capsys.readouterr().out)
    for c in report["checks"]:
        assert ("why" in c and "fix" in c) == (not c["ok"])
    assert bag_diff.main([str(BASE), str(BAD)]) == 1
    out = capsys.readouterr().out
    assert out.count("why:") == out.count("fix:") == 5


def test_errors_say_what_to_do_next(tmp_path, capsys):
    bad = tmp_path / "empty.db3"
    bad.write_bytes(b"")
    for path in (tmp_path / "missing.mcap", tmp_path, bad):
        assert bag_diff.main([str(path), str(path)]) == 2
        err = capsys.readouterr().err
        assert err.startswith("error:") and "hint:" in err and "--demo" in err
        assert "Traceback" not in err
    assert "no such table" not in err or "not a readable rosbag2" in err


def test_html_report_marks_failures_and_escapes():
    report = {"passed": False, "new_topics": ["/a<b>"], "checks": [
        {"check": "count", "subject": "/x<y>", "ok": False, "detail": "10 -> 20 (+100.0%)", "change": 1.0, "tol": 0.1,
         "why": "w", "fix": "f"},
        {"check": "gap", "subject": "/z", "ok": True, "detail": "d", "value": 0.01, "limit": 0.05}]}
    page = bag_diff.html_report(report)
    assert "FAIL: 1 of 2 checks failed" in page and "✕ fail" in page and "✓ ok" in page
    assert "/x<y>" not in page and "/x&lt;y&gt;" in page and "/a&lt;b&gt;" in page


def test_serve_stays_inside_root_and_checks_host(tmp_path):
    import http.client
    import threading
    (tmp_path / "run1").mkdir()
    (tmp_path / "run1" / "x.mcap").write_bytes(b"")
    server, _ = bag_diff.make_server(tmp_path, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def get(path, host=None):
        conn = http.client.HTTPConnection("127.0.0.1", server.server_address[1])
        conn.request("GET", path, headers={"Host": host} if host else {})
        return conn.getresponse().read().decode()
    try:
        assert '"bag": true' in get("/api/ls?path=run1")
        assert "outside the folder" in get("/api/ls?path=..")
        assert "forbidden host" in get("/api/ls?path=", host="evil.example")
    finally:
        server.shutdown()
        server.server_close()


def _read_csv(path):
    import csv
    with open(path, newline="", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    return rows[0], [[float(v) for v in row] for row in rows[1:]]


def test_csv_has_a_time_axis_and_a_rate_per_topic_and_run(tmp_path, capsys):
    out = tmp_path / "rate.csv"
    assert bag_diff.main([str(BASE), str(BAD), "--csv", str(out)]) == 1
    header, rows = _read_csv(out)
    assert header[0] == "time"
    assert {"/scan/baseline_hz", "/scan/candidate_hz", "/cmd_vel/candidate_hz", "/tf/baseline_hz"} <= set(header)
    assert all(len(row) == len(header) for row in rows)
    times = [row[0] for row in rows]
    assert times == sorted(times) and times[0] == 0.0
    col = {name: i for i, name in enumerate(header)}
    base_scan = sum(row[col["/scan/baseline_hz"]] for row in rows)
    cand_scan = sum(row[col["/scan/candidate_hz"]] for row in rows)
    assert base_scan == 100 and cand_scan < base_scan          # 100 baseline scans; the regression drops some
    assert sum(row[col["/cmd_vel/candidate_hz"]] for row in rows) == 0   # /cmd_vel is silent in the candidate


def test_csv_bin_and_ignore_options(tmp_path):
    out = tmp_path / "r.csv"
    assert bag_diff.main([str(BASE), str(BAD), "--csv", str(out), "--csv-bin", "2", "--ignore", "^/tf"]) == 1
    header, rows = _read_csv(out)
    assert not any(name.startswith("/tf") for name in header)
    assert [row[0] for row in rows][:3] == [0.0, 2.0, 4.0]
    assert sum(row[header.index("/odom/baseline_hz")] * 2 for row in rows) == 200


def test_csv_rejects_a_bad_bin_and_a_bad_path(tmp_path, capsys):
    with pytest.raises(SystemExit):
        bag_diff.main([str(BASE), str(BAD), "--csv", str(tmp_path / "x.csv"), "--csv-bin", "0"])
    assert bag_diff.main([str(BASE), str(BAD), "--csv", str(tmp_path / "no" / "x.csv")]) == 2
    assert "error:" in capsys.readouterr().err


def test_html_report_survives_zero_gap_limit():
    report = {"passed": False, "new_topics": [], "checks": [
        {"check": "gap", "subject": "/z", "ok": False, "detail": "d", "value": 0.2, "limit": 0.0},
        {"check": "gap", "subject": "/y", "ok": True, "detail": "d", "value": 0.0, "limit": 0.0}]}
    assert "Longest silence" in bag_diff.html_report(report)


def test_serve_survives_odd_requests(tmp_path):
    import http.client
    import threading
    (tmp_path / "a.mcap").write_bytes(b"")
    server, _ = bag_diff.make_server(tmp_path, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def call(method, path, body=None, headers=None):
        conn = http.client.HTTPConnection("127.0.0.1", server.server_address[1], timeout=3)
        conn.request(method, path, body=body, headers=headers or {})
        resp = conn.getresponse()
        return resp.status, resp.read().decode()
    js = {"Content-Type": "application/json"}
    try:
        assert "error" in call("GET", "/api/ls?path=a%00b")[1]
        for body in ('["x"]', '{}', '{"baseline":null,"candidate":"a.mcap"}', '{"baseline":["x"],"candidate":1}'):
            status, text = call("POST", "/api/compare", body, js)
            assert status == 200 and "error" in text
        assert call("POST", "/api/compare", "{}", {"Content-Type": "text/plain;x=json"})[0] == 403
        assert "too large" in call("POST", "/api/compare", "{}", {**js, "Content-Length": "-1"})[1]
    finally:
        server.shutdown()
        server.server_close()


def cdr(strings, doubles):
    out = bytearray(8 if strings else 0)  # header stamp
    for text in strings:
        out.extend(b"\0" * (-len(out) % 4))
        out.extend(struct.pack("<I", len(text) + 1) + text.encode() + b"\0")
    out.extend(b"\0" * (-len(out) % 8))
    out.extend(struct.pack(f"<{len(doubles)}d", *doubles))
    return b"\x00\x01\x00\x00" + bytes(out)


def drive(path, step=0.01, speed=0.2, origin=0.0, stamped=False, writer=samples.write_mcap):
    """One second of driving along x."""
    twist = "/cmd_vel_stamped" if stamped else "/cmd_vel"
    msgs = []
    for i in range(20):
        t = samples.SECOND + i * samples.SECOND // 20
        msgs.append(("/odom", t, cdr(["odom", "base_link"], [origin + step * i, 0, 0, 0, 0, 0, 1])))
        velocity = [speed, 0, 0, 0, 0, 0]
        msgs.append((twist, t, cdr(["base_link"], velocity) if stamped else cdr([], velocity)))
    writer(path, msgs)
    return str(path)


def value_failures(capsys, base, cand, *extra):
    bag_diff.main([base, cand, "--values", "--json", *extra])
    return failures(json.loads(capsys.readouterr().out))


@pytest.mark.parametrize("writer,name", [(samples.write_mcap, "a.mcap"), (samples.write_sqlite, "a.db3")])
def test_values_ignore_the_odometry_origin(tmp_path, capsys, writer, name):
    base = drive(tmp_path / ("base_" + name), writer=writer)
    cand = drive(tmp_path / name, origin=5.0, writer=writer)
    assert value_failures(capsys, base, cand) == set()


def test_robot_that_never_moves_fails(tmp_path, capsys):
    base, cand = drive(tmp_path / "a.mcap", step=0.05), drive(tmp_path / "b.mcap", step=0.0)
    assert bag_diff.main([base, cand]) == 0
    capsys.readouterr()
    assert value_failures(capsys, base, cand) == {("distance", "/odom"), ("final_pose", "/odom")}


def test_faster_command_fails_until_allowed(tmp_path, capsys):
    base, cand = drive(tmp_path / "a.mcap"), drive(tmp_path / "b.mcap", speed=0.5)
    assert value_failures(capsys, base, cand) == {("speed", "/cmd_vel")}
    assert value_failures(capsys, base, cand, "--speed-tol", "2") == set()


def test_stamped_twist(tmp_path, capsys, monkeypatch):
    monkeypatch.setitem(samples.TYPES, "/cmd_vel_stamped", "geometry_msgs/msg/TwistStamped")
    base = drive(tmp_path / "a.mcap", stamped=True)
    cand = drive(tmp_path / "b.mcap", speed=0.5, stamped=True)
    assert value_failures(capsys, base, cand) == {("speed", "/cmd_vel_stamped")}


def test_values_with_unreadable_payload_is_an_error(capsys):
    assert bag_diff.main([str(BASE), str(BASE), "--values"]) == 2
    assert "truncated" in capsys.readouterr().err
