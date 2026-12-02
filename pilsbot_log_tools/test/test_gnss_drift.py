# gnss_drift on synthetic bags written here: drives and standstills, a
# known Gauss-Markov error plus jitter on /fix, plain and SBAS fixes,
# invalid fixes and a gap. No real bag is read.
from collections import Counter
import csv
from dataclasses import dataclass
import math
import re
import sqlite3

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
import numpy as np
import pytest
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import JointState
from sensor_msgs.msg import NavSatFix
from sensor_msgs.msg import NavSatStatus
from synthetic_gnss import gauss_markov
import yaml

from pilsbot_log_tools import gnss_drift
from pilsbot_log_tools.gauss_markov import Fit
from pilsbot_log_tools.gnss_drift import analyse
from pilsbot_log_tools.gnss_drift import Analysis
from pilsbot_log_tools.gnss_drift import AxisStats
from pilsbot_log_tools.gnss_drift import Config
from pilsbot_log_tools.gnss_drift import format_report
from pilsbot_log_tools.gnss_drift import GnssDriftError
from pilsbot_log_tools.gnss_drift import main
from pilsbot_log_tools.gnss_drift import RELAY_FALLBACK
from pilsbot_log_tools.gnss_drift import relay_model
from pilsbot_log_tools.gnss_drift import RelayModel
from pilsbot_log_tools.gnss_drift import Standstill

S = 10**9
START_NS = 1_700_000_000 * S
LAT0, LON0, ALT0 = 53.0758, 8.8072, 10.0
SIGMA, TAU, JITTER = 2.1, 30.0, 0.3
SPEED = 1.0                     # m/s east while driving
WHEEL_RADIUS = 0.08
REPORTED = {NavSatStatus.STATUS_FIX: 1.5 * 2.1, NavSatStatus.STATUS_SBAS_FIX: 1.5 * 0.1}


@dataclass
class Segment:
    kind: str                   # 'drive' or 'stand'
    seconds: int
    status: int = NavSatStatus.STATUS_FIX


# Standstills at [30, 730) plain and [760, 1660) SBAS; [1680, 1720) is too short.
TIMELINE = [
    Segment('drive', 30), Segment('stand', 700), Segment('drive', 30),
    Segment('stand', 900, NavSatStatus.STATUS_SBAS_FIX), Segment('drive', 20),
    Segment('stand', 40), Segment('drive', 20)]
NO_FIX_AT = (100, 200, 300)     # fix stamps t + 0.5 s
NAN_AT = (400, 500)
MISSING_AT = range(1000, 1005)  # no /fix message: a 6 s interval


def metres_per_degree(lat_deg):
    # WGS84, as the relay
    a, e2 = 6378137.0, 6.69437999014e-3
    lat = math.radians(lat_deg)
    s = 1.0 - e2 * math.sin(lat) ** 2
    return (math.radians(1.0) * a * (1.0 - e2) / s ** 1.5,
            math.radians(1.0) * a / math.sqrt(s) * math.cos(lat))


def stamp(ns):
    return Time(sec=ns // S, nanosec=ns % S)


def write_bag(uri, timeline=TIMELINE, storage_id='mcap', motion='odom', seed=11,
              odom_frame='odom', uptime_stamps=False, max_bagfile_duration=0,
              no_fix_at=NO_FIX_AT, nan_at=NAN_AT, missing_at=MISSING_AT, fix=True,
              motion_hz=2, odom_twist='speed', errors=None):
    """
    Write a bag; motion is 'odom', 'wheel_velocity', 'wheel_position', None, or a tuple of them.

    Odometry or wheel joints at motion_hz from t = 0, fixes at 1 Hz from t = 0.5 s.
    odom_twist 'nan' writes odometry with a NaN twist, 'none' the /odom topic
    without messages. errors(rng, times) -> (len(times), 3) replaces the
    Gauss-Markov error (east, north, up).
    """
    kinds = (motion,) if isinstance(motion, str) else tuple(motion or ())
    wheels = next((k for k in kinds if k != 'odom'), None)
    total = sum(s.seconds for s in timeline)
    edges = np.cumsum([0] + [s.seconds for s in timeline])

    def segment_at(t):
        return timeline[int(np.searchsorted(edges, t, side='right')) - 1]

    def east_at(t):
        east = 0.0
        for s, a, b in zip(timeline, edges[:-1], edges[1:]):
            if s.kind == 'drive':
                east += SPEED * max(0.0, min(t, b) - a)
        return east

    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id=storage_id,
                                     max_bagfile_duration=max_bagfile_duration),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {'/fix': 'sensor_msgs/msg/NavSatFix', '/odom': 'nav_msgs/msg/Odometry',
             '/joint_states': 'sensor_msgs/msg/JointState'}
    for topic in (['/fix'] if fix else []) + (['/odom'] if 'odom' in kinds else []) + (
            ['/joint_states'] if wheels else []):
        w.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type=types[topic], serialization_format='cdr'))

    messages = []
    wheel_angle = 0.0
    for k in range(total * motion_hz):
        t = k / motion_hz
        ns = START_NS + k * S // motion_hz
        moving = segment_at(t).kind == 'drive'
        if 'odom' in kinds and odom_twist != 'none':
            odom = Odometry()
            odom.header.stamp = stamp(4711 * S + k * S // motion_hz) if uptime_stamps \
                else stamp(ns)
            odom.header.frame_id, odom.child_frame_id = odom_frame, 'base_footprint'
            odom.twist.twist.linear.x = SPEED if moving else 1e-4
            odom.twist.twist.angular.z = 0.05 if moving else 0.0
            if odom_twist == 'nan':
                odom.twist.twist.linear.x = odom.twist.twist.angular.z = math.nan
            messages.append(('/odom', odom, ns))
        if wheels:
            rate = SPEED / WHEEL_RADIUS if moving else 0.0
            js = JointState(name=['rear_wheel_left_joint', 'rear_wheel_right_joint',
                                  'steering_axle_joint'])
            js.header.stamp = stamp(ns)
            js.position = [wheel_angle, wheel_angle, 0.0]
            if wheels == 'wheel_velocity':
                js.velocity = [rate, rate, 0.0]
            wheel_angle += rate / motion_hz
            messages.append(('/joint_states', js, ns))

    rng = np.random.default_rng(seed)
    fix_times = np.arange(total) + 0.5
    errors = errors(rng, fix_times) if errors else \
        gauss_markov(rng, fix_times, SIGMA, TAU, JITTER, columns=3)
    north_m, east_m = metres_per_degree(LAT0)
    for i, t in enumerate(fix_times if fix else []):
        second = int(t)
        if second in missing_at:
            continue
        ns = START_NS + second * S + S // 2
        f = NavSatFix()
        f.header.stamp, f.header.frame_id = stamp(ns), 'gps'
        f.status.status = segment_at(t).status
        f.status.service = NavSatStatus.SERVICE_GPS
        e, n, u = errors[i]
        f.latitude = LAT0 + n / north_m
        f.longitude = LON0 + (east_at(t) + e) / east_m
        f.altitude = ALT0 + 2.0 * u
        if second in no_fix_at:
            f.status.status = NavSatStatus.STATUS_NO_FIX
        if second in nan_at:
            f.latitude = f.longitude = math.nan
        reported = REPORTED[segment_at(t).status] ** 2
        f.position_covariance = [reported, 0.0, 0.0, 0.0, reported, 0.0, 0.0, 0.0, 4 * reported]
        f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        messages.append(('/fix', f, ns))

    for topic, msg, ns in sorted(messages, key=lambda m: m[2]):
        w.write(topic, serialize_message(msg), ns)
    w.close()
    return uri


@pytest.fixture(scope='module')
def bags(tmp_path_factory):
    return tmp_path_factory.mktemp('bags')


@pytest.fixture(scope='module')
def bag(bags):
    return write_bag(bags / 'drive_and_stand')


@pytest.fixture(scope='module')
def analysis(bag):
    return analyse([bag], Config())


# Standstills


def test_finds_the_standstills_trimmed_at_both_ends(analysis):
    # Odometry (2 Hz) still from 30.0 to 729.5 s; 2 s trimmed at each end.
    first, second = analysis.standstills
    assert first.start == pytest.approx(32.0)
    assert first.duration == pytest.approx(695.5)
    assert second.start == pytest.approx(762.0)
    assert second.duration == pytest.approx(895.5)
    assert analysis.motion_source == '/odom'


def test_a_standstill_shorter_than_min_standstill_is_ignored(bag):
    result = analyse([bag], Config(min_standstill=30.0))
    assert [round(s.start) for s in result.standstills] == [32, 762, 1682]


def test_counts_plain_sbas_and_skipped_fixes(analysis):
    first, second = analysis.standstills
    # Fixes at 32.5 ... 727.5 s: 696, of them 3 without a fix and 2 NaN.
    assert first.counts == {'plain': 691, 'sbas': 0, 'gbas': 0, 'no_fix': 3, 'nan': 2}
    # 762.5 ... 1657.5 s: 896, of them 5 missing.
    assert second.counts == {'plain': 0, 'sbas': 891, 'gbas': 0, 'no_fix': 0, 'nan': 0}
    assert analysis.skipped == {'no_fix': 3, 'nan': 2}


def test_reports_gaps_between_fixes(analysis):
    first, second = analysis.standstills
    assert (first.gaps, second.gaps) == (0, 1)
    assert second.longest_gap == pytest.approx(6.0)


def test_per_axis_statistics_are_about_the_standstills_mean(analysis):
    first = analysis.standstills[0]
    for axis in ('east', 'north', 'up'):
        stats = first.axes[axis]
        assert 0.0 < stats.std < stats.max
        assert 0.0 < stats.drift <= 2.0 * stats.max
    # up was written with twice the error
    assert first.axes['up'].std > first.axes['east'].std


def test_reported_sigma_per_class(analysis):
    first, second = analysis.standstills
    assert first.reported['plain'] == pytest.approx((3.15, 3.15))
    assert second.reported['sbas'] == pytest.approx((0.15, 0.15))


# The fit


@pytest.mark.parametrize('status', ['plain', 'sbas'])
def test_recovers_sigma_and_tau_pooled_per_class(analysis, status):
    pooled = analysis.pooled[status]
    assert abs(math.log(pooled.sigma / SIGMA)) <= 2.0 * pooled.se['sigma']
    assert abs(math.log(pooled.tau / TAU)) <= 2.0 * pooled.se['tau']
    assert pooled.sigma == pytest.approx(SIGMA, rel=0.35)
    assert 'gbas' not in analysis.pooled


def test_each_standstill_gets_its_own_fit(analysis):
    first, second = analysis.standstills
    assert set(first.fits) == {'plain'}
    assert set(second.fits) == {'sbas'}
    assert first.fits['plain'].fixes == 691


def test_short_runs_of_a_status_are_left_out_of_the_fits(bags):
    # 20 SBAS fixes inside a plain standstill: counted, not fitted.
    timeline = [Segment('drive', 10), Segment('stand', 60),
                Segment('stand', 20, NavSatStatus.STATUS_SBAS_FIX), Segment('stand', 70),
                Segment('drive', 10)]
    uri = write_bag(bags / 'flicker', timeline, no_fix_at=(), nan_at=(), missing_at=())
    [standstill] = analyse([uri], Config()).standstills
    assert standstill.counts['sbas'] == 20
    assert set(standstill.fits) == {'plain'}
    assert standstill.fits['plain'].runs == 2


# Inputs


def to_foxy_format(uri):
    """
    Turn a sqlite3 bag Humble wrote into Foxy's format, in place.

    Foxy's rosbag2 (0.3) wrote metadata version 4 (no per-file list) and a
    .db3 without Humble's schema and metadata tables, with its own QoS
    strings; the Kohlfahrt bags are in WAL mode.
    """
    [db3] = uri.glob('*.db3')
    db = sqlite3.connect(db3)
    db.execute('PRAGMA journal_mode=WAL')
    db.execute('DROP TABLE schema')
    db.execute('DROP TABLE metadata')
    db.execute('UPDATE topics SET offered_qos_profiles = ?', (FOXY_QOS,))
    db.commit()
    db.close()
    info = yaml.safe_load((uri / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    info['version'] = 4
    del info['files']
    for t in info['topics_with_message_count']:
        t['topic_metadata']['offered_qos_profiles'] = FOXY_QOS
    (uri / 'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': info}))
    return uri


# As Foxy's ros2 bag record stored a reliable, volatile publisher's QoS.
FOXY_QOS = ('- history: 3\n  depth: 0\n  reliability: 1\n  durability: 2\n'
            '  deadline:\n    sec: 2147483647\n    nsec: 4294967295\n'
            '  lifespan:\n    sec: 2147483647\n    nsec: 4294967295\n'
            '  liveliness: 1\n'
            '  liveliness_lease_duration:\n    sec: 2147483647\n    nsec: 4294967295\n'
            '  avoid_ros_namespace_conventions: false')


def test_reads_a_foxy_sqlite3_bag_directly(bags):
    # Foxy: odometry in odom_raw, stamped with the uptime; the recording time counts.
    timeline = [Segment('drive', 10), Segment('stand', 120), Segment('drive', 10)]
    uri = to_foxy_format(write_bag(
        bags / 'foxy', timeline, storage_id='sqlite3', odom_frame='odom_raw',
        uptime_stamps=True, no_fix_at=(), nan_at=(), missing_at=()))
    [db3] = uri.glob('*.db3')
    tables = {r[0] for r in sqlite3.connect(db3).execute(
        "SELECT name FROM sqlite_master WHERE type = 'table'")}
    assert tables == {'topics', 'messages'}
    [standstill] = analyse([uri], Config()).standstills
    assert standstill.start == pytest.approx(12.0)
    assert standstill.counts['plain'] == 116


def test_reads_a_bag_split_into_several_mcap_files(bags):
    uri = write_bag(bags / 'split', max_bagfile_duration=300)
    assert len(list(uri.glob('*.mcap'))) > 1
    result = analyse([uri], Config())
    assert [round(s.start) for s in result.standstills] == [32, 762]
    assert result.standstills[1].counts['sbas'] == 891


def test_reads_a_split_recording_without_metadata_from_its_directory(bags):
    # A crash or power cut on the robot leaves the .mcap files without metadata.yaml.
    uri = write_bag(bags / 'split_without_metadata', max_bagfile_duration=300)
    (uri / 'metadata.yaml').unlink()
    assert len(list(uri.glob('*.mcap'))) > 1
    result = analyse([uri], Config())
    assert [round(s.start) for s in result.standstills] == [32, 762]
    assert result.standstills[1].counts['sbas'] == 891


def test_a_truncated_last_mcap_file_is_read_up_to_its_end(bags):
    # A power cut mid-write: no metadata.yaml, the last file without its footer.
    uri = write_bag(bags / 'split_truncated', max_bagfile_duration=300)
    (uri / 'metadata.yaml').unlink()
    last = sorted(uri.glob('*.mcap'), key=lambda f: int(f.stem.rsplit('_', 1)[1]))[-1]
    last.write_bytes(last.read_bytes()[:len(last.read_bytes()) // 2])
    result = analyse([uri], Config())
    assert [round(s.start) for s in result.standstills][:2] == [32, 762]


def test_an_unreadable_file_is_a_clear_error(tmp_path, capsys):
    broken = tmp_path / 'broken.mcap'
    broken.write_bytes(b'\x89MCAP0\r\n' + bytes(range(256)) * 4)
    with pytest.raises(GnssDriftError, match='broken.mcap'):
        analyse([broken], Config())
    assert main([str(broken)]) == 1
    assert capsys.readouterr().err.startswith('gnss_drift: error: ')


def test_a_bag_given_twice_counts_once(bags):
    timeline = [Segment('drive', 10), Segment('stand', 120), Segment('drive', 10)]
    uri = write_bag(bags / 'twice', timeline, no_fix_at=(), nan_at=(), missing_at=())
    [standstill] = analyse([uri, uri], Config()).standstills
    assert standstill.counts['plain'] == 116


@pytest.mark.parametrize('motion', ['wheel_velocity', 'wheel_position'])
def test_without_odom_the_wheel_speeds_tell_the_standstills(bags, motion):
    timeline = [Segment('drive', 10), Segment('stand', 120), Segment('drive', 10)]
    uri = write_bag(bags / motion, timeline, motion=motion, motion_hz=10,
                    no_fix_at=(), nan_at=(), missing_at=())
    result = analyse([uri], Config())
    assert result.motion_source == '/joint_states (wheel speeds)'
    [standstill] = result.standstills
    assert standstill.start == pytest.approx(12.0, abs=0.15)


@pytest.mark.parametrize('odom_twist', ['nan', 'none'])
def test_odometry_without_a_finite_twist_is_a_clear_error(bags, odom_twist, capsys):
    # Controllers configured but never active (hoverboard off): /odom is
    # there, but tells nothing. Not 'no standstill'.
    uri = write_bag(bags / f'odom_{odom_twist}', odom_twist=odom_twist)
    with pytest.raises(GnssDriftError, match='/odom has no message with a finite twist'):
        analyse([uri], Config())
    assert main([str(uri)]) == 1
    assert 'no standstill' not in capsys.readouterr().out


def test_odometry_without_a_finite_twist_falls_back_to_the_wheel_speeds(bags):
    timeline = [Segment('drive', 10), Segment('stand', 120), Segment('drive', 10)]
    uri = write_bag(bags / 'odom_nan_wheels', timeline, motion=('odom', 'wheel_velocity'),
                    odom_twist='nan', no_fix_at=(), nan_at=(), missing_at=())
    result = analyse([uri], Config())
    assert result.motion_source == \
        '/joint_states (wheel speeds; /odom has no message with a finite twist)'
    [standstill] = result.standstills
    assert standstill.start == pytest.approx(12.0, abs=0.6)


def test_without_odom_and_wheel_speeds_is_a_clear_error(bags, capsys):
    uri = write_bag(bags / 'fix_only', motion=None)
    with pytest.raises(GnssDriftError, match='/odom.*/joint_states'):
        analyse([uri], Config())
    assert main([str(uri)]) == 1
    assert '/odom' in capsys.readouterr().err


def test_without_fix_is_a_clear_error(bags):
    uri = write_bag(bags / 'odom_only', fix=False)
    with pytest.raises(GnssDriftError, match='/fix'):
        analyse([uri], Config())


# Command line


def test_prints_the_report_with_the_relay_comparison(bag, tmp_path, capsys):
    script = tmp_path / 'relay.py'
    script.write_text('GNSS_SIGMA_DRIFT = 1.5\nGNSS_TAU = 60.0\nGNSS_SIGMA_JITTER = 0.2\n')
    assert main([str(bag), '--relay-script', str(script)]) == 0
    out = capsys.readouterr().out
    assert 'standstills: 2' in out
    assert 'not observable' in out
    assert 'poorly determined' in out
    relay = [line for line in out.splitlines() if line.startswith('relay model')]
    assert relay and 'drift 1.5 m' in relay[0] and 'tau 60 s' in relay[0] \
        and 'jitter 0.2 m' in relay[0] and str(script) in relay[0]
    assert any(line.strip().startswith('plain vs relay') for line in out.splitlines())
    assert any(line.strip().startswith('SBAS vs relay') for line in out.splitlines())


def random_walk(rng, times):
    # Steps of 0.2 m per second, no jitter: tau poorly determined, jitter at its lower bound.
    return np.cumsum(rng.normal(0.0, 0.2, (len(times), 3)), axis=0)


def white(rng, times):
    return rng.normal(0.0, 1.0, (len(times), 3))


def report(uri, capsys):
    assert main([str(uri)]) == 0
    return capsys.readouterr().out


def fit_lines(out):
    return [line for line in out.splitlines() if 'fit plain:' in line or
            line.strip().startswith('plain:')]


def test_report_of_a_drift_like_a_random_walk(bags, capsys):
    timeline = [Segment('drive', 10), Segment('stand', 300), Segment('drive', 10)]
    uri = write_bag(bags / 'random_walk', timeline, errors=random_walk,
                    no_fix_at=(), nan_at=(), missing_at=())
    out = report(uri, capsys)
    lines = fit_lines(out)
    assert len(lines) == 2                      # the standstill's fit and the pooled one
    for line in lines:
        assert re.search(r'jitter 0\.0\d m \(at the bound\)', line)
    assert out.count('runs < 5 tau: tau and sigma are poorly determined '
                     '(only sigma^2/tau holds)') == 2
    assert 'biased low' not in out.split('notes:')[0]
    [relay] = [line for line in out.splitlines() if 'plain vs relay' in line]
    assert relay.endswith('(runs short: tau and drift are not reliable)')


def fitted(tau, at_bound, tau_limit):
    return Fit(sigma=2.0, tau=tau, jitter=0.3, se={'sigma': 0.1, 'tau': math.inf, 'jitter': 0.05},
               at_bound=frozenset(at_bound), fixes=600, runs=2, longest=300.0,
               white_sigma=1.5, drift_likelihood_ratio=80.0, _tau_limit=lambda z: tau_limit)


def analysis_with(f):
    axes = {a: AxisStats(std=1.0, max=2.0, drift=0.5) for a in ('east', 'north', 'up')}
    standstill = Standstill(number=1, start=10.0, duration=300.0, start_ns=START_NS,
                            counts={'plain': 300, 'sbas': 0, 'gbas': 0, 'no_fix': 0, 'nan': 0},
                            gaps=0, longest_gap=1.0, axes=axes, reported={}, fits={'plain': f})
    return Analysis(bags=['bag'], config=Config(), motion_source='/odom',
                    fixes=Counter(plain=300), skipped={'no_fix': 0, 'nan': 0},
                    standstills=[standstill], pooled={'plain': f}, reported={})


RELAY = RelayModel(sigma_drift=2.0, tau=120.0, sigma_jitter=0.3, source='relay.py')


def test_report_of_a_tau_at_its_upper_bound():
    # Indistinguishable from a random walk: tau has only a lower limit.
    out = format_report(analysis_with(fitted(1e5, {'tau'}, 400.0)), RELAY)
    lines = fit_lines(out)
    assert len(lines) == 2
    for line in lines:
        assert 'tau >= 400 s (at the bound: a random walk to the data)' in line
    assert out.count('runs < 5 tau: tau and sigma are poorly determined') == 2
    [relay] = [line for line in out.splitlines() if 'plain vs relay' in line]
    assert 'tau x833.33 [3.33, open]' in relay
    assert relay.endswith('(runs short: tau and drift are not reliable)')


def test_report_of_a_tau_at_its_lower_bound():
    # Faster than the fixes: tau has only an upper limit, and the runs are long enough.
    out = format_report(analysis_with(fitted(0.5, {'tau_low'}, 0.7)), RELAY)
    lines = fit_lines(out)
    assert len(lines) == 2
    for line in lines:
        assert 'tau <= 0.7 s (at the lower bound: faster than the fixes, hard to tell ' \
            'from the jitter)' in line
    assert 'runs < 5 tau' not in out
    [relay] = [line for line in out.splitlines() if 'plain vs relay' in line]
    assert 'tau x0.00 [0.00, 0.01]' in relay
    assert 'runs short' not in relay


def test_report_of_white_errors_shows_no_drift(bags, capsys):
    # No drift to fit: neither a random walk nor a short-run bias.
    timeline = [Segment('drive', 10), Segment('stand', 100), Segment('drive', 10)]
    uri = write_bag(bags / 'white', timeline, errors=white,
                    no_fix_at=(), nan_at=(), missing_at=())
    out = report(uri, capsys)
    lines = fit_lines(out)
    assert len(lines) == 2
    for line in lines:
        assert 'no drift detectable' in line
        assert re.search(r'white ([\d.]+) m', line)
        assert 0.8 < float(re.search(r'white ([\d.]+) m', line)[1]) < 1.2
    assert 'random walk' not in out
    assert 'poorly determined (only' not in out
    [relay] = [line for line in out.splitlines() if 'plain vs relay' in line]
    assert 'no drift detectable' in relay and 'runs short' not in relay


def test_no_standstill_long_enough_is_reported_with_exit_code_0(bag, capsys):
    assert main([str(bag), '--min-standstill', '1000']) == 0
    out = capsys.readouterr().out
    assert 'no standstill of at least 1000 s' in out


def test_csv_holds_the_deviations_of_every_valid_fix(bag, tmp_path, analysis):
    path = tmp_path / 'deviations.csv'
    assert main([str(bag), '--csv', str(path)]) == 0
    with path.open() as f:
        rows = list(csv.DictReader(f))
    assert list(rows[0]) == ['standstill', 't', 'status', 'east', 'north', 'up',
                             'reported_sigma_east', 'reported_sigma_north']
    assert len(rows) == 691 + 891
    first = [float(r['east']) for r in rows if r['standstill'] == '1']
    assert np.mean(first) == pytest.approx(0.0, abs=1e-6)
    assert {r['status'] for r in rows} == {'plain', 'sbas'}


# The relay's model


def test_relay_model_reads_the_constants_from_a_script(tmp_path):
    script = tmp_path / 'relay.py'
    script.write_text('import math\nGNSS_SIGMA_DRIFT = 1.5  # m\nGNSS_TAU = 60.0\n'
                      'GNSS_SIGMA_JITTER = 0.2\nOTHER = math.pi\n')
    model = relay_model(script)
    assert (model.sigma_drift, model.tau, model.sigma_jitter) == (1.5, 60.0, 0.2)
    assert model.source == str(script)


def test_relay_model_without_the_constants_is_an_error(tmp_path):
    script = tmp_path / 'relay.py'
    script.write_text('GNSS_TAU = 60.0\n')
    with pytest.raises(GnssDriftError, match='GNSS_SIGMA_DRIFT'):
        relay_model(script)


def test_built_in_relay_model_matches_the_installed_relay():
    # Keeps the fallback copy in step with pilsbot_simulation.
    try:
        installed = relay_model()
    except GnssDriftError:
        pytest.fail('the installed relay has no readable constants')
    if installed.source == RELAY_FALLBACK.source:
        pytest.skip('pilsbot_simulation is not installed')
    assert (installed.sigma_drift, installed.tau, installed.sigma_jitter) == (
        RELAY_FALLBACK.sigma_drift, RELAY_FALLBACK.tau, RELAY_FALLBACK.sigma_jitter)


def test_relay_model_falls_back_without_pilsbot_simulation(monkeypatch):
    def missing(name):
        raise gnss_drift.PackageNotFoundError(name)
    monkeypatch.setattr(gnss_drift, 'get_package_prefix', missing)
    assert relay_model() == RELAY_FALLBACK
