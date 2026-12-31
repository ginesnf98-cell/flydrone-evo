from dataclasses import asdict

import numpy as np
import pytest

from flydrone.circuits import MODELS
from flydrone.protocol import ALL_VARIANTS, SPACES, decode, encode, free_params


@pytest.mark.parametrize("variant", ALL_VARIANTS)
def test_encode_decode_round_trip(variant):
    x = np.random.default_rng(0).uniform(0.05, 0.95, len(free_params(variant)))
    assert np.allclose(encode(variant, decode(variant, x)), x)


@pytest.mark.parametrize("variant", ALL_VARIANTS)
def test_fixed_parameters_stay_fixed(variant):
    v = ALL_VARIANTS[variant]
    params = asdict(decode(variant, np.ones(len(free_params(variant)))))
    assert all(params[k] == value for k, value in v.fixed)


def test_every_parameter_has_a_search_range():
    for model, (cls, _, _) in MODELS.items():
        assert list(SPACES[model]) and set(SPACES[model]) == set(asdict(cls()))
