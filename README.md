# bag_diff

Regression check for ROS 2 bags. Compare a known-good recording with a new one and get a pass/fail report you can run in CI.

Reads rosbag2 sqlite3 (`.db3`) and MCAP, including file-compressed `.zstd` bags, as single files or bag directories. Needs Python 3.8+ and no ROS install.

## Usage

```bash
python3 bag_diff.py samples/baseline.mcap samples/regressed.db3
```

```
FAIL missing  /cmd_vel: no messages in candidate
FAIL count    /scan: 100 -> 73 (-27.0%)
FAIL rate     /scan: 10.00 -> 7.27 Hz (-27.3%)
FAIL gap      /scan: max 0.100 -> 1.600 s (limit 0.200 s)
FAIL tf_jump  map -> odom: jumps 0 -> 1 (largest 1.50 m, 0.0 deg)
FAIL: 5 of 12 checks failed
```

Exit code: `0` pass, `1` regression, `2` bag could not be read or compared.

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

Use `--tolerance TOPIC=PERCENT` (repeatable, glob patterns such as `/camera/*=25` work) to override both the count and rate tolerance for chosen topics; the first matching option wins. Use `--ignore REGEX` for irregular topics such as `/rosout`, `--json` for machine-readable output and `-v` to list passing checks.

Counts are compared as totals, so record both bags over the same scenario and duration. Times are bag receive times. `/tf_static` is only checked for presence, type and count.

## CI

```yaml
- run: python3 bag_diff.py golden/nav.mcap results/nav.mcap
```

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
