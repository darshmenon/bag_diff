# bag_diff

Regression check for ROS 2 bags. Compare a known-good recording with a new one and get a pass/fail report you can run in CI.

Reads rosbag2 sqlite3 (`.db3`) and MCAP, including file-compressed `.zstd` bags, as single files or bag directories. Needs Python 3.8+ and no ROS install.

## Checked on real data

Only two real bags were available on the development machine, and they are different scenarios (140 s and 692 s), so they are not a valid before/after pair and no regression is claimed. Reading their raw timestamps did show what `ros2 bag info` does not: the longer bag has a 0.35 s silence on `/odom`, `/tf` and `/clock` (largest gap in the shorter one: 0.03 s on `/odom`, 0.05 s on `/tf`). `ros2 bag info` reports only message counts and duration for both. A real regression needs two recordings of the same scenario; point `bag_diff` at those.

## Install and first run

```bash
pip install git+https://github.com/darshmenon/bag_diff.git
bag_diff --demo
```

`--demo` builds two small sample bags (one MCAP, one sqlite3) and compares them, so it needs no robot, no ROS and no bag of your own. It prints (exit code 1, because the second bag regressed):

```
FAIL missing  /cmd_vel: no messages in candidate
     why: a topic the known-good run published is silent now, so whatever consumes it gets nothing
     fix: check that the publishing node started and that the topic was recorded; use --ignore if it is meant to be gone
FAIL count    /scan: 100 -> 73 (-27.0%)
     why: the run produced noticeably fewer or more messages, so a node dropped data, stalled or ran a different scenario
     fix: compare run length and scenario, then look for dropped frames or CPU load; widen --count-tol or --tolerance TOPIC=PERCENT if intended
FAIL rate     /scan: 10.00 -> 7.27 Hz (-27.3%)
     why: the publishing frequency changed, usually from load or a changed timer, which affects filters and control loops
     fix: check CPU load and timer settings of the publisher; widen --rate-tol or --tolerance TOPIC=PERCENT if intended
FAIL gap      /scan: max 0.100 -> 1.600 s (limit 0.200 s)
     why: a long silence is a stall or dropout, even when the average rate still looks fine
     fix: look at what ran in that window (logs, CPU, disk); raise --gap-factor or --min-gap for bursty topics
FAIL tf_jump  map -> odom: jumps 0 -> 1 (largest 1.50 m, 0.0 deg)
     why: the pose jumps more often than before, a sign of localization or odometry glitches
     fix: inspect the pose source around the jump; raise --jump-translation or --jump-rotation if the jumps are expected
FAIL: 5 of 12 checks failed
```

To also install the `zstandard` and `lz4` packages for compressed bags, use `pip install "bag-diff[compressed] @ git+https://github.com/darshmenon/bag_diff.git"`. You can also run `bag_diff.py` straight from a checkout.

## Use on your own bags

```bash
bag_diff golden/nav.mcap results/nav.mcap
```

Exit code: `0` pass, `1` regression, `2` bag could not be read or compared.

Each failed check says why it matters and what to change. The same `why` and `fix` fields are in the `--json` output and in the JUnit report.

## Look at the result

```bash
bag_diff good.mcap new.mcap --html report.html   # one self-contained page you can open or attach to a ticket
bag_diff --serve ~/bags                          # local web page: click a baseline bag and a candidate bag, see the report
```

The report shows each topic's change from the baseline against the allowed band, the longest silence against its limit, and every failure with why it matters and how to fix it. Failures carry a label and a mark, not only a colour, and there is a table of every check. `--serve` listens on 127.0.0.1 only, stays inside the folder you give it and does not upload anything.

## Plot the rates in PlotJuggler

```bash
bag_diff good.mcap new.mcap --csv rates.csv      # message rate over time, baseline and candidate side by side
```

`rates.csv` has one row per second (`--csv-bin 0.5` changes that) and two columns per topic, `<topic>/baseline_hz` and `<topic>/candidate_hz`. Time is seconds from each bag's own first message, so the two runs line up. The demo bags give:

```
time,/cmd_vel/baseline_hz,/cmd_vel/candidate_hz,/odom/baseline_hz,/odom/candidate_hz,/scan/baseline_hz,/scan/candidate_hz,...
0,10,0,20,20,10,9,...
1,10,0,20,20,10,8,...
```

In PlotJuggler choose Import data, pick `rates.csv` and `time` as the time column, then drag `/scan/baseline_hz` and `/scan/candidate_hz` onto one plot: the candidate sags where the scan dropped out, and `/cmd_vel/candidate_hz` sits at zero. Any spreadsheet opens the file too. I checked the file by reading it back and testing its columns and values; I have not opened it in the PlotJuggler window itself because it is not installed here.

## Why this and not ros2 bag info or rqt_bag

`ros2 bag info` summarizes one bag and `rqt_bag` lets you look at one bag by eye. Neither says whether a new recording is worse than a good one. `bag_diff` compares two bags topic by topic (message count, rate, longest silence, message type, transform jumps), exits non-zero on a regression and explains each finding, so a CI job can fail on it without anyone watching a plot. It reads the bag files directly and needs no ROS install.

## Checks

| Check | Fails when | Option (default) |
|---|---|---|
| missing | a baseline topic has no messages | |
| type | a topic changed message type | |
| count | message count changed too much | `--count-tol` (0.1) |
| rate | average rate changed too much | `--rate-tol` (0.1) |
| gap | longest silence grew | `--gap-factor` (2.0), `--min-gap` (0.05 s) |
| tf | a transform disappeared | |
| tf_jump | a transform jumps more often than in the baseline | `--jump-translation` (0.5 m), `--jump-rotation` (30 deg) |

Use `--tolerance TOPIC=PERCENT` (repeatable, glob patterns such as `/camera/*=25` work) to override both the count and rate tolerance for chosen topics; the first matching option wins. Use `--ignore REGEX` for irregular topics such as `/rosout`, `--json` for machine-readable output, `--junit FILE` to also write a JUnit XML report (one test case per check) and `-v` to list passing checks.

Counts are compared as totals, so record both bags over the same scenario and duration. Times are bag receive times. `/tf_static` is only checked for presence, type and count.

## CI

The exit code gates the job, so the shortest form is one line:

```yaml
- run: bag_diff golden/nav.mcap results/nav.mcap
```

[`examples/github-actions.yml`](examples/github-actions.yml) is a complete workflow to copy: it installs the tool, compares with a golden bag, prints the report in the job summary, keeps the JUnit file as an artifact and still fails the job on a regression.

## Limits

- zstd and lz4 compressed MCAP chunks are read with the `zstandard` or `lz4` Python package, or the `zstd` or `lz4` command if the package is missing. The command is slower on bags with many chunks.
- rosbag2 file compression (`.db3.zstd`, `.mcap.zstd`) is read by decompressing each file to a temporary file, with the `zstandard` package or the `zstd` command.

## Development

```bash
python3 make_samples.py   # regenerate samples/
python3 -m pytest -q
```

## Credits

Inspired by [rosbag2](https://github.com/ros2/rosbag2), whose storage layout and `ros2 bag info` summary are the starting point, and by the [MCAP](https://mcap.dev) format and its specification. TF messages follow [tf2_msgs](https://github.com/ros2/geometry2).
