"""Test helper: a first-order Gauss-Markov error plus white jitter, like the sim relay's."""
import math

import numpy as np


def gauss_markov(rng, times, sigma, tau, jitter, columns=2):
    """
    Return errors (len(times), columns) at times [s].

    Stationary from the first sample; each column an independent realisation.
    """
    times = np.asarray(times, dtype=float)
    drift = np.empty((len(times), columns))
    drift[0] = rng.normal(0.0, sigma, columns)
    for i in range(1, len(times)):
        a = math.exp(-(times[i] - times[i - 1]) / tau)
        drift[i] = a * drift[i - 1] + \
            math.sqrt(1.0 - a * a) * sigma * rng.normal(0.0, 1.0, columns)
    return drift + rng.normal(0.0, jitter, (len(times), columns))
