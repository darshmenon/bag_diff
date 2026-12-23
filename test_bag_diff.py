import json
import shutil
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
