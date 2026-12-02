# pilsbot_log_tools

Desktop tools for Pilsbot bags.

- `convert_legacy_bag`: converts a Foxy-era (Kohlfahrt) bag to the Humble
  frames and topics, as MCAP (ADR 0002, ADR 0006). See
  `ros2 run pilsbot_log_tools convert_legacy_bag --help`.
- `gnss_drift`: measures the GNSS receiver's error from the standstills in
  bags and compares it with the sim relay's model (below).

## gnss_drift

The sim's GNSS relay (`pilsbot_simulation` `scripts/gnss_imu_relay.py`)
models the u-blox M8 from its data sheet: a Gauss-Markov drift per axis
(sigma, correlation time tau) plus white jitter, at 1 Hz. The localisation
tests' tolerances rest on it. `gnss_drift` measures the same quantities on
the real receiver, from bags (pilsbot/pilsbot_bringup#22).

```bash
ros2 run pilsbot_log_tools gnss_drift <bag> [<bag> ...] [--csv deviations.csv]
```

- `<bag>`: a bag directory, or a `.mcap` / `.db3` file. A recording split
  into several files (`recording.yaml` splits every 300 s) is read as one,
  from its directory, also when a crash or power cut left it without
  `metadata.yaml` (then every `.mcap` file in it is read, else every
  `.db3`); several bags or files on the command line are read together,
  sorted by recording time. A file rosbag2 cannot open or read is an error
  naming the file. A truncated last MCAP file is read up to where it ends.
- `--fix-topic /fix`, `--odom-topic /odom`: the topics. Without odometry,
  or with odometry that has no finite twist (controllers configured but
  never active, ADR 0007), the wheel joints in `--joint-states-topic
  /joint_states` (their velocity, else the change of their position) tell
  the standstills; the report's motion source says which. Without either,
  the tool stops with an error.
- `--min-standstill 60`: shortest standstill [s] after `--trim 2` s are cut
  from both ends (the receiver settling after the stop).
- `--speed-threshold 0.02` m/s, `--yaw-rate-threshold 0.02` rad/s,
  `--wheel-threshold 0.05` rad/s: what counts as standing.
  `--max-motion-gap 1` s without odometry ends a standstill.
- `--min-run 30`: fixes of one status in a row needed for the fit.
- `--csv FILE`: every fix in a standstill with its deviation from the
  standstill's mean (east, north, up in metres) and the reported sigma, for
  plotting.
- `--relay-script FILE`: the relay to compare with; by default the installed
  `pilsbot_simulation`'s, whose constants (`GNSS_SIGMA_DRIFT`, `GNSS_TAU`,
  `GNSS_SIGMA_JITTER`) are read from the source. Without `pilsbot_simulation`
  a built-in copy is used (a test keeps it in step), and the report says so.

No standstill long enough: the tool says so and exits with 0.

### Old Foxy bags

Foxy-era sqlite3 bags are read directly, no `convert_legacy_bag` needed:
`/fix` and `/odom` have the same types, and only the odometry's speeds and
the recording times are used (Foxy's odometry is in `odom_raw` at the front
axle and stamped with the uptime, which does not matter here).

```bash
cp -r /path/to/kohl_2023_... /tmp/kohl_copy     # optional, see below
ros2 run pilsbot_log_tools gnss_drift /tmp/kohl_copy
```

Reading a WAL-mode sqlite3 bag (as the Kohlfahrt bags are) creates `-wal`
and `-shm` files next to the `.db3`, and sqlite may checkpoint the `.db3`
itself: run on a copy if the original must stay byte-identical. Bags that
were converted to MCAP later but kept a `metadata.yaml` naming a deleted
`.db3` are read from their `.mcap` files.

`pilsbot_gnss_receiver`'s `u-blox.yaml` sets no `epe_quality*` before
pilsbot/pilsbot_gnss_receiver#2, so `nmea_navsat_driver`'s defaults apply: the reported sigma is HDOP x 4 m for
plain fixes and HDOP x 0.1 m for SBAS fixes. The report shows it next to the
measured spread.

### Output

Per standstill:

- start (seconds since the start of the bags, and UTC), duration;
- fix counts by status: plain (`STATUS_FIX`, GGA quality 1), SBAS
  (`STATUS_SBAS_FIX`, GGA quality 2), GBAS; fixes without a fix
  (`STATUS_NO_FIX`) or with NaN are skipped and counted; gaps (an interval
  between fixes longer than 1.5 times the median);
- per axis (east, north, up, in a local ENU frame at the standstill's mean):
  std and largest deviation about the mean, and the drift (range of a 10 s
  moving mean);
- the reported sigma (median HDOP x epe) per status;
- a Gauss-Markov fit per status: drift sigma, tau, jitter with 68 %
  intervals, the total sigma, and sigma^2/tau. If the drift fits no
  better than white noise alone (2 x log-likelihood gain below 10), the
  line says "no drift detectable" and gives the white sigma instead: the
  errors are white, or their drift is slower than the runs.

Over all standstills: the fit pooled per status (plain and SBAS apart; each
run of one status has its own mean, and long runs weigh more), the median
reported sigma, and the comparison with the relay as ratios with intervals:

```
relay model (.../gnss_imu_relay.py): drift 2.1 m, tau 120 s, jitter 0.3 m per axis; total 2.12 m
    plain vs relay: drift x1.03 [0.92, 1.15], tau x0.25 [0.19, 0.31], jitter x1.03 [0.96, 1.10], total x1.03
```

The fit is a restricted maximum likelihood (REML) fit of the relay's model
to both horizontal axes (`gauss_markov.py`): it integrates each run's
unknown mean out instead of subtracting the sample mean, handles gaps, and
gives standard errors from the likelihood's curvature. Vertical is shown,
not fitted.

### What a standstill can and cannot show

- **The bias is not observable.** The true antenna position is unknown, so
  the error's constant part over a standstill cannot be told from the
  position. Error components that vary slower than the standstills last
  look like bias and are missing from sigma: the receiver's total error
  can be larger than the fit says. Comparing with a surveyed point would
  show the bias; standstills do not.
- **tau needs standstills of several tau.** From shorter ones tau is poorly
  determined, and sigma with it; only sigma^2/tau (how fast the error
  wanders) is well determined. Fitted one at a time, short standstills
  give a tau biased low: in the tests (true tau 120 s, 40 standstills of
  120 s, each fitted alone) the median estimate is below 0.85 tau and some
  fits cannot tell the drift from a random walk; with standstills of 20 tau
  the median is within 15 %. Pooled, short standstills scatter both ways:
  6 pooled fits of 60 standstills of 120 s each (true tau 200 s) gave 93 to
  1728 s, median 177 s. The report flags fits whose longest run is shorter
  than 5 times the upper end of tau's interval, and shows an open interval
  when tau runs to its bound.
- **std and max about a standstill's mean understate the error** for the
  same reason: the mean absorbs the slow part of the drift.
- **Standing is not driving.** The M8's navigation filter may smooth or
  hold the position while the receiver stands, and multipath changes when
  the antenna moves. Standstills show the error's slow variation, not
  necessarily its behaviour while driving.
- Several long standstills (10 minutes and more, under open sky and under
  trees or between buildings, with and without SBAS) give the best numbers.

Changing the relay or the tolerances with these numbers is a separate
ticket.
