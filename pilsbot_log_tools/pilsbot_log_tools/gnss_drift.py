"""
Measure the GNSS receiver's error variation from standstills in bags.

While the robot provably stands (odometry below small thresholds, or the
wheel speeds in /joint_states if the bag has no odometry), the antenna does
not move, so the fixes' deviations from the standstill's mean show how the
receiver's error varies. Per standstill: fix counts by status (plain GPS,
SBAS), skipped and missing fixes, per-axis spread in a local ENU frame, the
drift of a moving mean, the reported sigma (HDOP x epe from
nmea_navsat_driver), and a Gauss-Markov fit (sigma, tau, jitter). Over all
standstills: the fit pooled per status, next to the sim relay's model
(pilsbot_simulation gnss_imu_relay.py).

What a standstill cannot show: the constant part of the error (the bias).
Errors that vary slower than the standstills last look like bias and are
missing from sigma, and tau from standstills shorter than about 5 tau is
poorly determined. The report says when that applies, and when the data
show no drift at all.

Input: rosbag2 bags (directories or .mcap/.db3 files), MCAP or sqlite3,
several at once (a recording split into files, in any order; a directory
without metadata.yaml is read file by file). Foxy-era
sqlite3 bags are read directly; convert_legacy_bag is not needed (their
odometry is in odom_raw at the front axle and stamped with the uptime: only
its speeds and the recording times are used). Reading a WAL-mode sqlite3
bag creates -wal and -shm files next to it: run on a copy if the original
must stay byte-identical. All times are recording times.
"""
import argparse
import ast
from collections import Counter
import csv
from dataclasses import dataclass
from dataclasses import field
from datetime import datetime
from datetime import timezone
import math
from pathlib import Path
import sys
from typing import NamedTuple

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import PackageNotFoundError
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import NavSatFix
from sensor_msgs.msg import NavSatStatus
import yaml

from pilsbot_log_tools.gauss_markov import DRIFT_LIKELIHOOD_RATIO
from pilsbot_log_tools.gauss_markov import fit
from pilsbot_log_tools.gauss_markov import Series
from pilsbot_log_tools.gauss_markov import SHORT_RUN_TAUS

S = 1e9
NAVSATFIX = 'sensor_msgs/msg/NavSatFix'
ODOMETRY = 'nav_msgs/msg/Odometry'
JOINT_STATE = 'sensor_msgs/msg/JointState'
# NavSatStatus -> class; nmea_navsat_driver: GGA quality 1 -> FIX, 2 (DGPS,
# SBAS) -> SBAS_FIX, 4, 5, 9 -> GBAS_FIX.
CLASSES = {NavSatStatus.STATUS_FIX: 'plain', NavSatStatus.STATUS_SBAS_FIX: 'sbas',
           NavSatStatus.STATUS_GBAS_FIX: 'gbas'}
LABELS = {'plain': 'plain', 'sbas': 'SBAS', 'gbas': 'GBAS'}
AXES = ('east', 'north', 'up')
GAP_FACTOR = 1.5                # an interval > 1.5 x the median between fixes is a gap

# WGS84
SEMI_MAJOR_AXIS = 6378137.0
ECCENTRICITY_SQUARED = 6.69437999014e-3


class Fix(NamedTuple):
    t: int                      # recording time [ns]
    status: int
    latitude: float
    longitude: float
    altitude: float
    sigma_east: float           # m reported (HDOP x epe), NaN if unknown
    sigma_north: float

    @property
    def kind(self):
        """'no_fix', 'nan', or the class of a valid fix."""
        if self.status < NavSatStatus.STATUS_FIX:
            return 'no_fix'
        if not all(math.isfinite(v) for v in (self.latitude, self.longitude, self.altitude)):
            return 'nan'
        return CLASSES.get(self.status, 'gbas')


@dataclass(frozen=True)
class RelayModel:
    sigma_drift: float
    tau: float
    sigma_jitter: float
    source: str

    @property
    def total(self):
        return math.hypot(self.sigma_drift, self.sigma_jitter)


RELAY_SCRIPT = 'lib/pilsbot_simulation/gnss_imu_relay.py'
RELAY_CONSTANTS = {'GNSS_SIGMA_DRIFT': 'sigma_drift', 'GNSS_TAU': 'tau',
                   'GNSS_SIGMA_JITTER': 'sigma_jitter'}
# Copy of the relay's defaults, for when pilsbot_simulation is not installed;
# a test checks it against the installed relay.
RELAY_FALLBACK = RelayModel(
    sigma_drift=2.10, tau=120.0, sigma_jitter=0.30,
    source='built-in copy of pilsbot_simulation scripts/gnss_imu_relay.py '
           '(pilsbot/pilsbot_simulation#21); pilsbot_simulation is not installed')


class GnssDriftError(Exception):
    pass


@dataclass
class Config:
    fix_topic: str = '/fix'
    odom_topic: str = '/odom'
    joint_states_topic: str = '/joint_states'
    min_standstill: float = 60.0        # s
    speed_threshold: float = 0.02       # m/s, |vx| and |vy| of the odometry
    yaw_rate_threshold: float = 0.02    # rad/s
    wheel_threshold: float = 0.05       # rad/s, every wheel joint
    trim: float = 2.0                   # s cut from both ends of a standstill
    max_motion_gap: float = 1.0         # s without odometry ends a standstill
    drift_window: float = 10.0          # s, moving mean for the drift
    min_run: int = 30                   # fixes of one status in a row, for the fit


@dataclass
class AxisStats:
    std: float                  # m, about the standstill's mean
    max: float                  # m, largest |deviation|
    drift: float                # m, range of the drift_window moving mean


@dataclass
class Standstill:
    number: int
    start: float                # s since the start of the bag(s)
    duration: float             # s
    start_ns: int
    counts: dict                # plain, sbas, gbas, no_fix, nan
    gaps: int
    longest_gap: float          # s, longest interval between fixes (0 with < 2)
    axes: dict                  # east, north, up -> AxisStats
    reported: dict              # class -> median reported sigma (east, north) [m]
    fits: dict                  # class -> gauss_markov.Fit
    runs: dict = field(repr=False, default_factory=dict)        # class -> [Series]
    deviations: list = field(repr=False, default_factory=list)  # CSV rows


@dataclass
class Analysis:
    bags: list
    config: Config
    motion_source: str
    fixes: Counter              # valid fixes per class over the whole input
    skipped: dict               # no_fix, nan over the whole input
    standstills: list
    pooled: dict                # class -> Fit
    reported: dict              # class -> median reported sigma (east, north) in standstills


# Relay model


def _module_constants(path, names):
    tree = ast.parse(Path(path).read_text(), filename=str(path))
    values = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 \
                and isinstance(node.targets[0], ast.Name) and node.targets[0].id in names:
            try:
                values[node.targets[0].id] = float(ast.literal_eval(node.value))
            except ValueError:
                pass
    return values


def relay_model(script=None):
    """
    Return the sim relay's GNSS model: from script, else the installed relay's.

    The constants are read from the source without running it. Without
    pilsbot_simulation, RELAY_FALLBACK.
    """
    if script is None:
        try:
            script = Path(get_package_prefix('pilsbot_simulation')) / RELAY_SCRIPT
        except PackageNotFoundError:
            return RELAY_FALLBACK
    try:
        values = _module_constants(script, RELAY_CONSTANTS)
    except (OSError, SyntaxError) as e:
        raise GnssDriftError(f'cannot read the relay model from {script}: {e}') from e
    missing = [name for name in RELAY_CONSTANTS if name not in values]
    if missing:
        raise GnssDriftError(f'{script} has no numeric {", ".join(missing)}')
    return RelayModel(source=str(script),
                      **{RELAY_CONSTANTS[name]: v for name, v in values.items()})


# Reading


def metres_per_degree(lat_deg):
    """(north, east): metres per degree of latitude and of longitude at lat_deg (WGS84)."""
    lat = math.radians(lat_deg)
    s = 1.0 - ECCENTRICITY_SQUARED * math.sin(lat) ** 2
    meridian = SEMI_MAJOR_AXIS * (1.0 - ECCENTRICITY_SQUARED) / s ** 1.5
    prime_vertical = SEMI_MAJOR_AXIS / math.sqrt(s)
    return math.radians(1.0) * meridian, math.radians(1.0) * prime_vertical * math.cos(lat)


def _storage_id(path):
    return 'mcap' if path.suffix == '.mcap' else 'sqlite3'


def bag_inputs(path):
    """
    [(uri, storage id)] to open for a bag directory or file.

    A directory whose metadata.yaml lists files that all exist (a recording
    split into several files, or a Foxy bag) is opened as a whole. Without
    usable metadata (left by a crash or a power cut, or naming a .db3 that
    was converted to MCAP and deleted), each .mcap file in it is opened, else
    each .db3 file.
    """
    path = Path(path)
    if not path.exists():
        raise GnssDriftError(f'{path} does not exist')
    if path.is_file():
        return [(str(path), _storage_id(path))]
    metadata = path / 'metadata.yaml'
    if metadata.is_file():
        try:
            info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            files = info.get('relative_file_paths') or []
            if files and all((path / f).is_file() for f in files):
                return [(str(path), info['storage_identifier'])]
        except (yaml.YAMLError, KeyError, TypeError):
            pass
    files = sorted(path.glob('*.mcap')) or sorted(path.glob('*.db3'))
    if not files:
        raise GnssDriftError(f'{path} has no usable metadata.yaml and no .mcap or .db3 file')
    return [(str(f), _storage_id(f)) for f in files]


def _open(uri, storage_id):
    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage_id),
                    rosbag2_py.ConverterOptions('cdr', 'cdr'))
    except RuntimeError as e:
        raise GnssDriftError(f'cannot open {uri} ({storage_id}): {e}') from e
    return reader


def _topic_types(bags):
    types = {}
    for uri, storage_id in bags:
        for t in _open(uri, storage_id).get_all_topics_and_types():
            if types.setdefault(t.name, t.type) != t.type:
                raise GnssDriftError(f'{t.name} has types {types[t.name]} and {t.type}')
    return types


def _reported_sigma(msg):
    """(east, north) sigma [m] nmea_navsat_driver reported: HDOP x epe; NaN if unknown."""
    if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
        return math.nan, math.nan
    return tuple(math.sqrt(v) if v >= 0.0 else math.nan
                 for v in (msg.position_covariance[0], msg.position_covariance[4]))


def _read(bags, config, motion_topic, motion_type):
    """
    Return (fixes, motion records) from all bags, each sorted by recording time.

    Motion records are (t, vx, vy, yaw rate) of odometry, or (t, {wheel
    joint: (position, velocity)}) of joint states. Only these values are
    kept, not the messages.
    """
    fixes, motion = [], []
    for uri, storage_id in bags:
        try:
            _read_bag(_open(uri, storage_id), config, motion_topic, motion_type, fixes, motion)
        except RuntimeError as e:
            raise GnssDriftError(f'cannot read {uri}: {e}') from e
    # One message per recording time: a file given twice counts once.
    fixes.sort(key=lambda f: f.t)
    motion.sort(key=lambda m: m[0])
    return ([f for i, f in enumerate(fixes) if i == 0 or f.t != fixes[i - 1].t],
            [m for i, m in enumerate(motion) if i == 0 or m[0] != motion[i - 1][0]])


def _read_bag(reader, config, motion_topic, motion_type, fixes, motion):
    reader.set_filter(rosbag2_py.StorageFilter(topics=[config.fix_topic, motion_topic]))
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic == config.fix_topic:
            m = deserialize_message(data, NavSatFix)
            fixes.append(Fix(t, m.status.status, m.latitude, m.longitude, m.altitude,
                             *_reported_sigma(m)))
        elif topic == config.odom_topic:
            twist = deserialize_message(data, motion_type).twist.twist
            motion.append((t, twist.linear.x, twist.linear.y, twist.angular.z))
        else:
            m = deserialize_message(data, motion_type)
            velocity = len(m.velocity) == len(m.name)
            motion.append((t, {
                name: (m.position[i] if i < len(m.position) else math.nan,
                       m.velocity[i] if velocity else math.nan)
                for i, name in enumerate(m.name) if 'wheel' in name}))


def _odometry_still(motion, config):
    """Return (times [ns], still) from odometry records."""
    times, still = [], []
    for t, vx, vy, yaw_rate in motion:
        if all(math.isfinite(v) for v in (vx, vy, yaw_rate)):
            times.append(t)
            still.append(abs(vx) < config.speed_threshold and abs(vy) < config.speed_threshold
                         and abs(yaw_rate) < config.yaw_rate_threshold)
    return np.array(times, dtype=np.int64), np.array(still, dtype=bool)


def _wheels_still(motion, config):
    """
    Return (times [ns], still) from joint states: all wheel joints below the threshold.

    The joint's velocity if published, else the change of its position since
    the previous message; a sample with an unknown wheel speed is left out.
    """
    times, still = [], []
    previous = {}
    for t, wheels in motion:
        rates = []
        for name, (position, velocity) in wheels.items():
            if math.isfinite(velocity):
                rate = velocity
            elif name in previous and t > previous[name][0] and math.isfinite(position):
                rate = (position - previous[name][1]) / ((t - previous[name][0]) / S)
            else:
                rate = math.nan
            if math.isfinite(position):
                previous[name] = (t, position)
            rates.append(rate)
        if rates and all(math.isfinite(r) for r in rates):
            times.append(t)
            still.append(all(abs(r) < config.wheel_threshold for r in rates))
    return np.array(times, dtype=np.int64), np.array(still, dtype=bool)


def find_standstills(times, still, config):
    """[(start, end)] in ns: still samples without a gap, trimmed, >= min_standstill."""
    windows = []
    start = previous = None
    for t, s in zip(list(times) + [None], list(still) + [False]):
        if start is not None and (not s or t - previous > config.max_motion_gap * S):
            begin, end = start + config.trim * S, previous - config.trim * S
            if end - begin >= config.min_standstill * S:
                windows.append((int(begin), int(end)))
            start = None
        if s and start is None:
            start = t
        previous = t
    return windows


# Statistics


def _moving_mean_range(t, values, window):
    """Range of the trailing moving mean over window [s], where the window is full."""
    if t[-1] - t[0] < window:
        return math.nan
    sums = np.concatenate([[0.0], np.cumsum(values)])
    first = np.searchsorted(t, t - window, side='left')
    full = t - window >= t[0]
    means = (sums[1:] - sums[first])[full] / (np.arange(len(t)) + 1 - first)[full]
    return float(means.max() - means.min())


def _runs(classes):
    """[(class, first, end)] of consecutive equal classes."""
    runs = []
    for i, c in enumerate(classes):
        if runs and runs[-1][0] == c:
            runs[-1][2] = i + 1
        else:
            runs.append([c, i, i + 1])
    return runs


def _standstill(number, window, fixes, start_ns, fix_period, config):
    begin, end = window
    inside = [f for f in fixes if begin <= f.t <= end]
    counts = {'plain': 0, 'sbas': 0, 'gbas': 0, 'no_fix': 0, 'nan': 0}
    counts.update(Counter(f.kind for f in inside))
    valid = [f for f in inside if f.kind in CLASSES.values()]
    intervals = np.diff([f.t for f in inside]) / S
    standstill = Standstill(
        number=number, start=(begin - start_ns) / S, duration=(end - begin) / S,
        start_ns=begin, counts=counts,
        gaps=int(np.sum(intervals > GAP_FACTOR * fix_period)),
        longest_gap=float(intervals.max()) if len(intervals) else 0.0,
        axes={}, reported={}, fits={})
    if len(valid) < 2:
        return standstill

    seconds = (np.array([f.t for f in valid], dtype=np.int64) - start_ns) / S
    lla = np.array([(f.latitude, f.longitude, f.altitude) for f in valid])
    mean = lla.mean(axis=0)
    north_m, east_m = metres_per_degree(mean[0])
    enu = np.column_stack([(lla[:, 1] - mean[1]) * east_m, (lla[:, 0] - mean[0]) * north_m,
                           lla[:, 2] - mean[2]])
    for i, axis in enumerate(AXES):
        standstill.axes[axis] = AxisStats(
            std=float(np.std(enu[:, i], ddof=1)), max=float(np.abs(enu[:, i]).max()),
            drift=_moving_mean_range(seconds, enu[:, i], config.drift_window))

    classes = [f.kind for f in valid]
    reported = np.array([(f.sigma_east, f.sigma_north) for f in valid])
    for c in sorted(set(classes)):
        standstill.reported[c] = _median(reported[[k == c for k in classes]])
    for c, first, stop in _runs(classes):
        if stop - first >= config.min_run:
            standstill.runs.setdefault(c, []).append(
                Series(seconds[first:stop], enu[first:stop, :2]))
    for c, series in standstill.runs.items():
        result = fit(series)
        if result is not None:
            standstill.fits[c] = result
    standstill.deviations = [
        (number, t, c, *xyz, *r) for t, c, xyz, r in zip(seconds, classes, enu, reported)]
    return standstill


def _median(values):
    """Per-column median of the finite values; NaN for a column without any."""
    out = []
    for column in np.asarray(values, dtype=float).reshape(-1, 2).T:
        finite = column[np.isfinite(column)]
        out.append(float(np.median(finite)) if len(finite) else math.nan)
    return tuple(out)


def analyse(paths, config):
    """Read the bags at paths and analyse their standstills."""
    paths = [str(p) for p in paths]
    bags = [b for p in paths for b in bag_inputs(p)]
    types = _topic_types(bags)

    def check(topic, expected):
        if topic in types and types[topic] != expected:
            raise GnssDriftError(f'{topic} is {types[topic]}, not {expected}')
        return topic in types

    if not check(config.fix_topic, NAVSATFIX):
        raise GnssDriftError(
            f'no {config.fix_topic} in {", ".join(paths)}; topics: {", ".join(sorted(types))}')
    candidates = ((config.odom_topic, ODOMETRY), (config.joint_states_topic, JOINT_STATE))
    sources = [topic for topic, expected in candidates if check(topic, expected)]
    if not sources:
        raise GnssDriftError(
            f'no {config.odom_topic} ({ODOMETRY}) and no {config.joint_states_topic} '
            f'({JOINT_STATE}) in {", ".join(paths)}: cannot tell when the robot stands '
            f'(--odom-topic, --joint-states-topic); topics: {", ".join(sorted(types))}')

    # Odometry first; the wheel speeds if the bag has no odometry, or no
    # usable one (controllers never active, a NaN twist).
    unusable = []
    for topic in sources:
        fixes, motion = _read(bags, config, topic, get_message(types[topic]))
        if topic == config.odom_topic:
            times, still = _odometry_still(motion, config)
            problem = f'{topic} has no message with a finite twist'
        else:
            times, still = _wheels_still(motion, config)
            problem = f'{topic} has no wheel joints with a speed or position'
        if len(times):
            break
        unusable.append(problem)
    else:
        raise GnssDriftError(f'{"; ".join(unusable)}: cannot tell when the robot stands')
    motion_source = topic if topic == config.odom_topic else \
        f'{topic} (wheel speeds{"".join("; " + u for u in unusable)})'
    if not fixes:
        raise GnssDriftError(f'{config.fix_topic} has no messages')
    start_ns = min(fixes[0].t, *(times[:1]))
    intervals = np.diff([f.t for f in fixes]) / S
    fix_period = float(np.median(intervals)) if len(intervals) else 1.0

    kinds = Counter(f.kind for f in fixes)
    totals = Counter({c: kinds[c] for c in CLASSES.values() if kinds[c]})
    skipped = {'no_fix': kinds['no_fix'], 'nan': kinds['nan']}
    standstills = [_standstill(i, w, fixes, start_ns, fix_period, config)
                   for i, w in enumerate(find_standstills(times, still, config), start=1)]

    pooled, reported = {}, {}
    for c in CLASSES.values():
        result = fit([s for st in standstills for s in st.runs.get(c, [])])
        if result is not None:
            pooled[c] = result
        rows = [d[-2:] for st in standstills for d in st.deviations if d[2] == c]
        if rows:
            reported[c] = _median(rows)
    return Analysis(bags=paths, config=config, motion_source=motion_source, fixes=totals,
                    skipped=skipped, standstills=standstills, pooled=pooled, reported=reported)


# Report


def _interval(f, name, unit, digits):
    value = getattr(f, name)
    low, high = f.interval(name)
    high_text = 'open' if math.isinf(high) else f'{high:.{digits}f}'
    return f'{value:.{digits}f} {unit} [{low:.{digits}f}, {high_text}]'


def _fit_line(f):
    runs = f'{f.fixes} fixes in {f.runs} run(s), longest {f.longest:.0f} s'
    if not f.drift_detected:
        return (f'no drift detectable (2 x log-likelihood gain over white noise '
                f'{f.drift_likelihood_ratio:.1f} < {DRIFT_LIKELIHOOD_RATIO:g}): white '
                f'{f.white_sigma:.2f} m; {runs}\n'
                f'        white errors, or a drift slower than the runs (it looks like '
                f'bias); sigma and tau not determined')
    if 'tau' in f.at_bound:
        tau = f'>= {f.interval("tau")[0]:.0f} s (at the bound: a random walk to the data)'
    elif 'tau_low' in f.at_bound:
        tau = (f'<= {f.interval("tau")[1]:.1f} s (at the lower bound: faster than the '
               f'fixes, hard to tell from the jitter)')
    else:
        tau = _interval(f, 'tau', 's', 0)
    jitter = _interval(f, 'jitter', 'm', 2) if 'jitter' not in f.at_bound else \
        f'{f.jitter:.2f} m (at the bound)'
    line = (f'drift {_interval(f, "sigma", "m", 2)}, tau {tau}, jitter {jitter}; '
            f'total {f.total:.2f} m; sigma^2/tau {f.diffusion:.4f} m^2/s; {runs}')
    if f.runs_short:
        line += (f'\n        runs < {SHORT_RUN_TAUS:.0f} tau: tau and sigma are poorly '
                 f'determined (only sigma^2/tau holds)')
    return line


def _ratio(f, name, model):
    """'x<ratio> [<68 % interval>]' of a fitted parameter over the model's."""
    low, high = f.interval(name)
    high_text = 'open' if math.isinf(high) else f'{high / model:.2f}'
    return f'x{getattr(f, name) / model:.2f} [{low / model:.2f}, {high_text}]'


def format_report(analysis, relay):
    c = analysis.config
    lines = [f'gnss_drift: {", ".join(analysis.bags)}',
             f'fix {c.fix_topic}, motion from {analysis.motion_source}']
    valid = ', '.join(f'{LABELS[k]} {analysis.fixes[k]}' for k in LABELS if analysis.fixes[k])
    lines.append(f'fixes: {sum(analysis.fixes.values())} valid ({valid or "none"}); skipped: '
                 f'{analysis.skipped["no_fix"]} without a fix, {analysis.skipped["nan"]} NaN')
    if analysis.motion_source == c.odom_topic:
        rule = f'|v| < {c.speed_threshold} m/s, |yaw rate| < {c.yaw_rate_threshold} rad/s'
    else:
        rule = f'every wheel < {c.wheel_threshold} rad/s'
    if not analysis.standstills:
        lines.append(f'no standstill of at least {c.min_standstill:g} s ({rule}, '
                     f'{c.trim:g} s trimmed at each end): nothing to report')
        return '\n'.join(lines) + '\n'
    lines.append(f'standstills: {len(analysis.standstills)} ({rule}, >= {c.min_standstill:g} s '
                 f'after trimming {c.trim:g} s at each end)')

    for st in analysis.standstills:
        utc = datetime.fromtimestamp(st.start_ns / S, timezone.utc).strftime('%Y-%m-%d %H:%M:%S')
        counts = ', '.join(f'{LABELS[k]} {st.counts[k]}' for k in LABELS if st.counts[k])
        lines += ['', f'#{st.number}  t {st.start:.1f} s ({utc} UTC), {st.duration:.1f} s: '
                      f'fixes {counts or "none"}; skipped {st.counts["no_fix"]} without a fix, '
                      f'{st.counts["nan"]} NaN; gaps {st.gaps} (longest interval '
                      f'{st.longest_gap:.1f} s)']
        if not st.axes:
            continue
        lines.append(f'    {"axis":6} {"std":>6} {"max":>6} {"drift":>6}   (m; drift: range '
                     f'of the {c.drift_window:g} s moving mean)')
        for axis in AXES:
            a = st.axes[axis]
            lines.append(f'    {axis:6} {a.std:6.2f} {a.max:6.2f} {a.drift:6.2f}')
        for k, (e, n) in st.reported.items():
            lines.append(f'    reported sigma {LABELS[k]}: east {e:.2f} m, north {n:.2f} m '
                         f'(median HDOP x epe)')
        for k, f in st.fits.items():
            lines.append(f'    fit {LABELS[k]}: {_fit_line(f)}')

    lines += ['', 'pooled (both horizontal axes, each run its own mean; 68 % intervals):']
    if not analysis.pooled:
        lines.append(f'    no run of {c.min_run} fixes with one status: no fit')
    for k, f in analysis.pooled.items():
        lines.append(f'    {LABELS[k]}: {_fit_line(f)}')
        if k in analysis.reported:
            e, n = analysis.reported[k]
            lines.append(f'        reported sigma (median HDOP x epe) east {e:.2f} m, north '
                         f'{n:.2f} m; fitted total {f.total:.2f} m')

    lines += ['', f'relay model ({relay.source}): drift {relay.sigma_drift:g} m, '
                  f'tau {relay.tau:g} s, jitter {relay.sigma_jitter:g} m per axis; total '
                  f'{relay.total:.2f} m']
    for k, f in analysis.pooled.items():
        if not f.drift_detected:
            lines.append(f'    {LABELS[k]} vs relay: no drift detectable, white '
                         f'x{f.white_sigma / relay.total:.2f} of the relay\'s total')
            continue
        lines.append(f'    {LABELS[k]} vs relay: drift {_ratio(f, "sigma", relay.sigma_drift)}, '
                     f'tau {_ratio(f, "tau", relay.tau)}, '
                     f'jitter {_ratio(f, "jitter", relay.sigma_jitter)}, '
                     f'total x{f.total / relay.total:.2f}'
                     + (' (runs short: tau and drift are not reliable)' if f.runs_short else ''))
    lines += [
        '',
        'notes:',
        '- The bias (the error constant over a standstill) is not observable: the true',
        '  position is unknown. Errors that vary slower than the standstills last look',
        '  like bias and are missing from sigma: the receiver\'s error can be larger.',
        f'- tau from standstills shorter than about {SHORT_RUN_TAUS:.0f} tau is poorly determined',
        '  (from a single one, biased low); std and max about the standstill mean',
        '  understate the error for the same reason. Long standstills weigh more in',
        '  the pooled fit.',
        '- The receiver may filter or hold its position while standing; driving can',
        '  look different.',
    ]
    return '\n'.join(lines) + '\n'


def write_csv(analysis, path):
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['standstill', 't', 'status', 'east', 'north', 'up',
                         'reported_sigma_east', 'reported_sigma_north'])
        for st in analysis.standstills:
            for number, t, c, e, n, u, re, rn in st.deviations:
                writer.writerow([number, f'{t:.3f}', c, f'{e:.4f}', f'{n:.4f}', f'{u:.4f}',
                                 f'{re:.4f}', f'{rn:.4f}'])


def main(argv=None):
    defaults = Config()
    parser = argparse.ArgumentParser(
        description=__doc__.strip(), formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='+',
                        help='bag directories or .mcap/.db3 files (several: read as one)')
    parser.add_argument('--fix-topic', default=defaults.fix_topic)
    parser.add_argument('--odom-topic', default=defaults.odom_topic)
    parser.add_argument('--joint-states-topic', default=defaults.joint_states_topic,
                        help='wheel speeds, used only if the bag has no odometry')
    parser.add_argument('--min-standstill', type=float, default=defaults.min_standstill,
                        help='s after trimming (default %(default)s)')
    parser.add_argument('--speed-threshold', type=float, default=defaults.speed_threshold,
                        help='m/s (default %(default)s)')
    parser.add_argument('--yaw-rate-threshold', type=float,
                        default=defaults.yaw_rate_threshold, help='rad/s (default %(default)s)')
    parser.add_argument('--wheel-threshold', type=float, default=defaults.wheel_threshold,
                        help='rad/s (default %(default)s)')
    parser.add_argument('--trim', type=float, default=defaults.trim,
                        help='s cut from both ends of a standstill (default %(default)s)')
    parser.add_argument('--max-motion-gap', type=float, default=defaults.max_motion_gap,
                        help='s without odometry that ends a standstill (default %(default)s)')
    parser.add_argument('--drift-window', type=float, default=defaults.drift_window,
                        help='s, moving mean for the drift (default %(default)s)')
    parser.add_argument('--min-run', type=int, default=defaults.min_run,
                        help='fixes of one status in a row for the fit (default %(default)s)')
    parser.add_argument('--csv', help='write every fix\'s deviation (m, ENU) to this file')
    parser.add_argument('--relay-script',
                        help='the relay to compare with (default: the installed '
                             'pilsbot_simulation gnss_imu_relay.py)')
    args = parser.parse_args(argv)
    config = Config(**{k: getattr(args, k) for k in vars(defaults)})
    try:
        relay = relay_model(args.relay_script)
        analysis = analyse(args.bags, config)
    except GnssDriftError as e:
        print(f'gnss_drift: error: {e}', file=sys.stderr)
        return 1
    print(format_report(analysis, relay), end='')
    if args.csv:
        write_csv(analysis, args.csv)
        print(f'deviations: {args.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
