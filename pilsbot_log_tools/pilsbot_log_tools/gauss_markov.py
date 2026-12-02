"""
Fit a first-order Gauss-Markov error plus white jitter to standstill data.

The model is the sim relay's (pilsbot_simulation gnss_imu_relay.py): per
axis, y(t) = mu + x(t) + w(t), with x a stationary Gauss-Markov process
(variance sigma^2, correlation time tau), w white jitter (variance
jitter^2), and mu a constant the data cannot separate from the true
position: the standstill's bias. Each Series column is one realisation with
its own mu; the parameters are shared by all of them.

The fit maximises the restricted likelihood (REML: the likelihood of the
data with each column's mu integrated out, Harville 1974), which takes the
unknown means into account; a plain fit about the sample mean would count
the drift the mean absorbed as missing variance. The GM process is Markov,
so its precision matrix is tridiagonal and the likelihood costs O(n) per
evaluation (banded Cholesky), for any spacing of the times.

What a standstill can show (README for more):
- mu, and so the receiver's bias, is not observable. Errors whose
  correlation time is much longer than the standstills look like bias and
  are missing from sigma.
- tau needs runs of several tau. From shorter runs the estimate is poorly
  determined (from a single run, biased low; pooled over many, scattered
  both ways) and may not separate from a random walk (tau at its upper bound
  or with a huge interval: only sigma^2 / tau, the diffusion, is
  determined). runs_short flags fits whose longest run is below
  SHORT_RUN_TAUS times the upper end of tau's interval.
- The data may show no drift at all: white errors, or a drift too slow to
  change within the runs. drift_detected compares the fit with white noise
  alone (likelihood ratio); without a detectable drift, sigma and tau mean
  nothing and total is the white sigma.

Uncertainties are standard errors of the logarithms (log sigma, log tau,
log jitter) from the curvature of the restricted likelihood; interval()
turns them into factors. A parameter at a bound has an open interval; tau
at a bound gets its other end from the profile likelihood.
"""
from dataclasses import dataclass
from dataclasses import field
import math

import numpy as np
from scipy.linalg import cho_solve_banded
from scipy.linalg import cholesky_banded
from scipy.linalg import LinAlgError
from scipy.optimize import brentq
from scipy.optimize import minimize
from scipy.optimize import minimize_scalar

PARAMETERS = ('sigma', 'tau', 'jitter')
TAU_MAX = 1e5                   # s; at this bound the drift is a random walk to the data
JITTER_RATIO_MIN = 3e-3         # jitter / sigma
JITTER_RATIO_MAX = 10.0
SHORT_RUN_TAUS = 5.0            # runs shorter than this many tau leave tau poorly determined
# 2 x log-likelihood gain over white noise for a drift to count: white noise
# gave at most 7.1 in 120 simulated runs of 100 to 900 fixes.
DRIFT_LIKELIHOOD_RATIO = 10.0
MIN_SAMPLES = 3                 # per run
_HESSIAN_STEP = 1e-2
_AT_BOUND = 1e-3                # in log space


@dataclass(frozen=True)
class Series:
    """Samples at times [s] (increasing); values (n,) or (n, columns)."""

    times: np.ndarray
    values: np.ndarray

    def __post_init__(self):
        times = np.asarray(self.times, dtype=float)
        values = np.asarray(self.values, dtype=float)
        if values.ndim == 1:
            values = values[:, None]
        if values.ndim != 2 or len(values) != len(times):
            raise ValueError(f'{len(times)} times but values of shape {values.shape}')
        if np.any(np.diff(times) <= 0.0):
            raise ValueError('times must increase')
        object.__setattr__(self, 'times', times)
        object.__setattr__(self, 'values', values)

    @property
    def span(self):
        return float(self.times[-1] - self.times[0]) if len(self.times) else 0.0


@dataclass
class Fit:
    sigma: float                # m, GM drift per axis
    tau: float                  # s
    jitter: float               # m, white, per axis
    se: dict                    # standard error of log(parameter); inf if open
    at_bound: frozenset         # parameters at a bound of the search
    fixes: int                  # samples (rows) used
    runs: int
    longest: float              # s, longest run
    white_sigma: float = math.nan   # m per axis, white noise alone fitted
    # 2 x (log-likelihood of the fit - of white noise alone)
    drift_likelihood_ratio: float = math.inf
    log_likelihood: float = field(repr=False, default=math.nan)
    # z -> the other end of tau's interval from the profile likelihood, for a
    # tau at a bound.
    _tau_limit: object = field(repr=False, compare=False, default=None)

    @property
    def drift_detected(self):
        """Whether the drift fits the data better than white noise alone."""
        return self.drift_likelihood_ratio >= DRIFT_LIKELIHOOD_RATIO

    @property
    def total(self):
        """
        Return the error's total sigma per axis, as in the relay's covariance.

        Without a detectable drift the white sigma: the fitted sigma is then arbitrary.
        """
        if not self.drift_detected:
            return self.white_sigma
        return math.hypot(self.sigma, self.jitter)

    @property
    def diffusion(self):
        """
        sigma^2 / tau [m^2/s]: what short runs determine, even without tau.

        Over dt << tau the drift changes by a variance of 2 sigma^2 / tau * dt.
        """
        return self.sigma ** 2 / self.tau

    @property
    def tau_separable(self):
        return 'tau' not in self.at_bound

    @property
    def runs_short(self):
        """
        Longest run below SHORT_RUN_TAUS times the upper end of tau's 68 % interval.

        False without a detectable drift: there is no tau to determine.
        """
        return self.drift_detected and self.longest < SHORT_RUN_TAUS * self.interval('tau')[1]

    def interval(self, name, z=1.0):
        """
        (low, high) of a parameter at z standard errors; open at a bound.

        tau at its upper bound: (profile limit, inf); at its lower bound: (0, profile limit).
        """
        if name == 'tau' and 'tau' in self.at_bound:
            return (self._tau_limit(z) if self._tau_limit else 0.0), math.inf
        if name == 'tau' and 'tau_low' in self.at_bound:
            return 0.0, (self._tau_limit(z) if self._tau_limit else math.inf)
        value, se = getattr(self, name), self.se[name]
        if not math.isfinite(se):
            return 0.0, math.inf
        return value * math.exp(-z * se), value * math.exp(z * se)


def _terms(series, tau, ratio):
    """
    Restricted log-likelihood pieces of one series at unit sigma.

    The covariance of a column is C = S + ratio * I, S the unit GM
    correlation. With the tridiagonal precision L = S^-1,
    C^-1 = I/ratio - (L + I/ratio)^-1 / ratio^2 and
    log det C = log det(L + I/ratio) + n log ratio + log det S.
    Returns (sum of log det C + log 1'C^-1 1, sum of the quadratic forms of
    the mean-free data, rows, columns).
    """
    t, y = series.times, series.values
    n, k = y.shape
    a = np.exp(-np.diff(t) / tau)
    q = -np.expm1(-2.0 * np.diff(t) / tau)          # 1 - a^2
    band = np.zeros((2, n))
    band[1] = 1.0 / ratio
    band[1, 0] += 1.0
    band[1, 1:] += 1.0 / q
    band[1, :-1] += a * a / q
    band[0, 1:] = -a / q
    try:
        chol = cholesky_banded(band, lower=False)
    except LinAlgError:
        return None
    log_det = 2.0 * np.log(chol[1]).sum() + n * math.log(ratio) + np.log(q).sum()
    rhs = np.column_stack([y, np.ones(n)])
    c_inv_rhs = rhs / ratio - cho_solve_banded((chol, False), rhs) / ratio ** 2
    gram = rhs.T @ c_inv_rhs
    s11 = gram[k, k]
    quadratic = float(np.sum(np.diag(gram)[:k] - gram[:k, k] ** 2 / s11))
    return k * (log_det + math.log(s11)), quadratic, n, k


def _pieces(series, tau, ratio):
    log_dets = quadratic = rows = columns = 0.0
    for s in series:
        terms = _terms(s, tau, ratio)
        if terms is None:
            return None
        log_dets += terms[0]
        quadratic += terms[1]
        rows += terms[2] * terms[3]
        columns += terms[3]
    return log_dets, quadratic, rows, columns


def _log_likelihood(series, variance, tau, ratio):
    pieces = _pieces(series, tau, ratio)
    if pieces is None:
        return -math.inf
    log_dets, quadratic, rows, columns = pieces
    dof = rows - columns
    return -0.5 * (log_dets + dof * math.log(variance) + quadratic / variance
                   + dof * math.log(2.0 * math.pi))


def restricted_log_likelihood(series, sigma, tau, jitter):
    """REML log-likelihood of the series (list of Series) at the parameters."""
    return _log_likelihood(series, sigma ** 2, tau, (jitter / sigma) ** 2)


def _concentrated(series, tau, ratio):
    """(-log-likelihood maximised over sigma, best sigma^2) at tau and jitter ratio."""
    pieces = _pieces(series, tau, ratio)
    if pieces is None:
        return math.inf, math.nan
    log_dets, quadratic, rows, columns = pieces
    dof = rows - columns
    variance = quadratic / dof
    if not variance > 0.0:
        return math.inf, math.nan
    return 0.5 * (log_dets + dof * math.log(variance) + dof
                  + dof * math.log(2.0 * math.pi)), variance


def fit(series):
    """Fit sigma, tau and jitter to a list of Series; None if too little data."""
    series = [s for s in series if len(s.times) >= MIN_SAMPLES]
    if not series:
        return None
    steps = np.concatenate([np.diff(s.times) for s in series])
    longest = max(s.span for s in series)
    log_tau_bounds = (math.log(0.5 * float(np.median(steps))), math.log(TAU_MAX))
    log_ratio_bounds = (2.0 * math.log(JITTER_RATIO_MIN), 2.0 * math.log(JITTER_RATIO_MAX))

    def objective(p):
        return _concentrated(series, math.exp(p[0]), math.exp(p[1]))[0]

    best = None
    # The last start finds a drift faster than a few fixes, which the others
    # miss in the flat white-noise valley at large tau.
    for tau0 in (longest / 4.0, longest, 4.0 * longest, 4.0 * float(np.median(steps))):
        start = [min(max(math.log(tau0), log_tau_bounds[0]), log_tau_bounds[1]),
                 math.log(0.05)]
        result = minimize(objective, start, method='Nelder-Mead',
                          bounds=[log_tau_bounds, log_ratio_bounds],
                          options={'xatol': 1e-4, 'fatol': 1e-7, 'maxiter': 2000})
        if best is None or result.fun < best.fun:
            best = result
    log_tau, log_ratio = best.x
    _, variance = _concentrated(series, math.exp(log_tau), math.exp(log_ratio))

    at_bound = set()
    if log_tau > log_tau_bounds[1] - _AT_BOUND:
        at_bound.add('tau')
    if log_tau < log_tau_bounds[0] + _AT_BOUND:
        at_bound.add('tau_low')
    if log_ratio < log_ratio_bounds[0] + _AT_BOUND or log_ratio > log_ratio_bounds[1] - _AT_BOUND:
        at_bound.add('jitter')

    theta = np.array([0.5 * math.log(variance), log_tau,
                      0.5 * (math.log(variance) + log_ratio)])
    se = _standard_errors(series, theta, at_bound)
    sigma, tau, jitter = np.exp(theta)

    def tau_limit(z):
        far = log_tau_bounds[0] if 'tau' in at_bound else log_tau_bounds[1]
        return _profile_tau_limit(series, best.fun + 0.5 * z * z, log_tau, far,
                                  log_ratio_bounds)

    white_nll, white_variance = _white(series)
    return Fit(sigma=float(sigma), tau=float(tau), jitter=float(jitter), se=se,
               at_bound=frozenset(at_bound), fixes=sum(len(s.times) for s in series),
               runs=len(series), longest=longest, white_sigma=math.sqrt(white_variance),
               drift_likelihood_ratio=max(0.0, 2.0 * (white_nll - best.fun)),
               log_likelihood=-best.fun,
               _tau_limit=tau_limit if {'tau', 'tau_low'} & at_bound else None)


def _white(series):
    """
    (-log-likelihood, variance) of white noise alone, the REML counterpart of _concentrated.

    C = v I per column: log det C + log 1'C^-1 1 = (n - 1) log v + log n.
    """
    quadratic = log_n = dof = 0.0
    for s in series:
        n, k = s.values.shape
        quadratic += float(np.sum((s.values - s.values.mean(axis=0)) ** 2))
        log_n += k * math.log(n)
        dof += (n - 1) * k
    variance = quadratic / dof
    if not variance > 0.0:
        return math.inf, 0.0
    return 0.5 * (log_n + dof * math.log(variance) + dof
                  + dof * math.log(2.0 * math.pi)), variance


def _profile_tau_limit(series, target, log_tau_hat, log_tau_far, log_ratio_bounds):
    """
    Return the tau between the estimate and log_tau_far where the profile reaches target.

    The profile -log-likelihood maximised over the jitter; if it stays below
    target up to log_tau_far: 0 (searching down) or inf (searching up).
    """
    def profile(log_tau):
        return minimize_scalar(
            lambda lr: _concentrated(series, math.exp(log_tau), math.exp(lr))[0],
            bounds=log_ratio_bounds, method='bounded', options={'xatol': 1e-3}).fun

    if profile(log_tau_far) <= target:
        return 0.0 if log_tau_far < log_tau_hat else math.inf
    return math.exp(brentq(lambda lt: profile(lt) - target, log_tau_far, log_tau_hat,
                           xtol=1e-3))


def _standard_errors(series, theta, at_bound):
    """Return the standard errors of log sigma, log tau, log jitter (Hessian)."""
    def negative(th):
        variance = math.exp(2.0 * th[0])
        return -_log_likelihood(series, variance, math.exp(th[1]),
                                math.exp(2.0 * (th[2] - th[0])))

    free = [i for i, name in enumerate(PARAMETERS)
            if not (name == 'tau' and ({'tau', 'tau_low'} & at_bound)
                    or name == 'jitter' and 'jitter' in at_bound)]
    se = {name: math.inf for name in PARAMETERS}
    h = _HESSIAN_STEP
    f0 = negative(theta)
    hessian = np.zeros((len(free), len(free)))
    for a, i in enumerate(free):
        for b, j in enumerate(free[a:], start=a):
            if i == j:
                up, down = theta.copy(), theta.copy()
                up[i] += h
                down[i] -= h
                hessian[a, a] = (negative(up) - 2.0 * f0 + negative(down)) / h ** 2
                continue
            corners = []
            for si, sj in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                p = theta.copy()
                p[i] += si * h
                p[j] += sj * h
                corners.append(negative(p))
            hessian[a, b] = hessian[b, a] = (
                corners[0] - corners[1] - corners[2] + corners[3]) / (4.0 * h * h)
    try:
        covariance = np.linalg.inv(hessian)
    except np.linalg.LinAlgError:
        return se
    for a, i in enumerate(free):
        if covariance[a, a] > 0.0 and np.all(np.isfinite(covariance[a])):
            se[PARAMETERS[i]] = math.sqrt(covariance[a, a])
    return se
