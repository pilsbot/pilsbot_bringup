# The Gauss-Markov fit on synthetic errors with known (sigma, tau, jitter).
# Seeds are fixed, so every case is deterministic; the tolerances are the
# fit's own standard errors, plus a plain bound on sigma.
import math

import numpy as np
import pytest
from synthetic_gnss import gauss_markov

from pilsbot_log_tools.gauss_markov import DRIFT_LIKELIHOOD_RATIO
from pilsbot_log_tools.gauss_markov import fit
from pilsbot_log_tools.gauss_markov import restricted_log_likelihood
from pilsbot_log_tools.gauss_markov import Series
from pilsbot_log_tools.gauss_markov import SHORT_RUN_TAUS


def runs(seed, sigma, tau, jitter, count, length, keep=1.0):
    """Return count standstills of length [s] at 1 Hz, each with its own unknown offset."""
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(count):
        times = np.arange(float(length))
        errors = gauss_markov(rng, times, sigma, tau, jitter) + rng.normal(0.0, 5.0, 2)
        kept = rng.random(len(times)) < keep
        kept[0] = True
        out.append(Series(times[kept], errors[kept]))
    return out


def within(estimate, true, se, z=2.0):
    return abs(math.log(estimate) - math.log(true)) <= z * se


def test_likelihood_matches_the_dense_gaussian_with_an_unknown_mean():
    # Uneven times; REML: the likelihood of the data's contrasts, the mean
    # integrated out (Harville 1974), written with the full covariance.
    rng = np.random.default_rng(3)
    times = np.cumsum(rng.uniform(0.5, 3.0, 40))
    values = rng.normal(0.0, 1.0, (40, 2)) + 7.0
    sigma, tau, jitter = 1.7, 25.0, 0.4
    cov = sigma ** 2 * np.exp(-np.abs(times[:, None] - times[None, :]) / tau) + \
        jitter ** 2 * np.eye(40)
    inv = np.linalg.inv(cov)
    ones = np.ones(40)
    expected = 0.0
    for y in values.T:
        quad = y @ inv @ y - (ones @ inv @ y) ** 2 / (ones @ inv @ ones)
        expected += -0.5 * (np.linalg.slogdet(cov)[1] + math.log(ones @ inv @ ones) + quad
                            + 39 * math.log(2.0 * math.pi))
    got = restricted_log_likelihood([Series(times, values)], sigma, tau, jitter)
    assert got == pytest.approx(expected, rel=1e-9)


@pytest.mark.parametrize('seed, sigma, tau, jitter, count, length', [
    (1, 2.1, 120.0, 0.3, 8, 1200),    # the relay's model, long standstills
    (2, 1.0, 30.0, 0.2, 6, 600),
    (3, 0.5, 300.0, 0.1, 6, 3600),
    (4, 2.1, 120.0, 0.3, 12, 300),    # many standstills of 2.5 tau
])
def test_recovers_sigma_tau_and_jitter_within_their_standard_errors(
        seed, sigma, tau, jitter, count, length):
    result = fit(runs(seed, sigma, tau, jitter, count, length))
    assert result.drift_detected
    assert result.tau_separable
    assert within(result.sigma, sigma, result.se['sigma'])
    assert within(result.tau, tau, result.se['tau'])
    assert within(result.jitter, jitter, result.se['jitter'])
    assert result.sigma == pytest.approx(sigma, rel=0.25)
    lo, hi = result.interval('tau', z=2.0)
    assert lo < tau < hi
    assert result.runs == count
    assert result.fixes == count * length
    assert result.longest == length - 1


def test_gaps_in_the_fixes_are_handled():
    result = fit(runs(5, 2.1, 60.0, 0.3, 6, 900, keep=0.7))
    assert within(result.sigma, 2.1, result.se['sigma'])
    assert within(result.tau, 60.0, result.se['tau'])


def test_tau_from_short_standstills_is_biased_low_or_not_separable():
    # One standstill as long as tau, 40 times: the median estimate is well
    # below the true tau, and some fits cannot tell the drift from a random
    # walk (only sigma^2 / tau is determined).
    estimates = [fit(runs(100 + i, 2.1, 120.0, 0.3, 1, 120)) for i in range(40)]
    taus = [e.tau for e in estimates]
    assert np.median(taus) < 0.85 * 120.0
    inseparable = [e for e in estimates if not e.tau_separable]
    assert inseparable
    assert np.mean([e.runs_short for e in estimates]) > 0.9
    assert all(math.isinf(e.interval('tau')[1]) for e in inseparable)


def test_tau_from_standstills_of_many_tau_is_not_biased():
    taus = [fit(runs(200 + i, 2.1, 30.0, 0.3, 1, 20 * 30)).tau for i in range(30)]
    assert np.median(taus) == pytest.approx(30.0, rel=0.15)


def test_the_spread_about_a_short_standstills_mean_underestimates_the_error():
    # The mean absorbs the slow part of the drift (and all of the bias).
    stds = [np.std(r.values, axis=0, ddof=1).mean()
            for r in runs(7, 2.1, 120.0, 0.3, 40, 120)]
    assert np.mean(stds) < 0.7 * math.hypot(2.1, 0.3)


def test_short_runs_are_flagged():
    # Against the upper end of tau's interval: the estimate itself runs low.
    result = fit(runs(8, 2.1, 120.0, 0.3, 4, 300))
    assert result.longest < SHORT_RUN_TAUS * result.interval('tau')[1]
    assert result.runs_short
    assert not fit(runs(1, 2.1, 120.0, 0.3, 8, 1200)).runs_short


def test_a_random_walk_leaves_tau_open_but_gives_the_diffusion():
    # Steps of variance 0.04 m^2 per second: a GM drift with
    # 2 sigma^2 / tau = 0.04 looks the same over 300 s.
    rng = np.random.default_rng(9)
    walk = np.cumsum(rng.normal(0.0, 0.2, (300, 2)), axis=0)
    result = fit([Series(np.arange(300.0), walk)])
    assert result.drift_detected
    assert result.runs_short
    assert result.interval('tau')[1] > 10 * 300.0
    assert result.diffusion == pytest.approx(0.2 ** 2 / 2.0, rel=0.3)


@pytest.mark.parametrize('seed, length', [(10, 100), (11, 100), (12, 300), (13, 900)])
def test_white_noise_shows_no_drift(seed, length):
    # Nothing to fit a drift to: no tau to be biased, the total is the white sigma.
    rng = np.random.default_rng(seed)
    result = fit([Series(np.arange(float(length)), rng.normal(0.0, 1.0, (length, 2)))])
    assert not result.drift_detected
    assert result.drift_likelihood_ratio < DRIFT_LIKELIHOOD_RATIO
    assert not result.runs_short
    assert result.white_sigma == pytest.approx(1.0, rel=0.1)
    assert result.total == result.white_sigma


def test_a_drift_faster_than_the_fixes_puts_tau_at_its_lower_bound():
    # Errors correlated only from one fix to the next (moving average): a GM
    # drift cannot be faster than half a step, so tau sits at that bound. The
    # correlation is clear, so it is a drift, not white noise; tau's interval
    # is closed above, and the runs are long enough for it.
    rng = np.random.default_rng(14)
    noise = rng.normal(0.0, 1.0, (3001, 2))
    values = noise[1:] + 0.12 * noise[:-1]
    result = fit([Series(np.arange(3000.0), values)])
    assert 'tau_low' in result.at_bound
    assert result.tau == pytest.approx(0.5)
    assert result.drift_detected
    low, high = result.interval('tau')
    assert low == 0.0 and result.tau < high < 2.0
    assert not result.runs_short


def test_too_few_samples_give_no_fit():
    assert fit([]) is None
    assert fit([Series(np.arange(2.0), np.zeros((2, 2)))]) is None


def test_series_takes_one_column_or_several():
    one = Series(np.arange(3.0), np.array([1.0, 2.0, 3.0]))
    assert one.values.shape == (3, 1)
    with pytest.raises(ValueError):
        Series(np.arange(3.0), np.zeros((4, 2)))
    with pytest.raises(ValueError):
        Series(np.array([0.0, 2.0, 1.0]), np.zeros((3, 2)))
