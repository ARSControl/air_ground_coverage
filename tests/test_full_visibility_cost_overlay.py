import numpy as np
import pytest
from evaluation.plot_full_visibility_locational_cost import common_window, validate_pairing, PAIR_FIELDS


def test_window_crops_longer_archive_without_extrapolation():
    times, masks = common_window(np.arange(91.), np.arange(61.))
    np.testing.assert_array_equal(times, np.arange(61.))
    assert masks[0].sum() == masks[1].sum() == 61
    with pytest.raises(ValueError, match='complete'):
        common_window(np.arange(31.), np.arange(61.))


def test_overlay_rejects_different_truth_even_with_same_seeds():
    a = {key: np.arange(3.) for key in PAIR_FIELDS}
    b = {key: value.copy() for key, value in a.items()}
    validate_pairing(a,b)
    b['truth_density'][0] = 99
    with pytest.raises(ValueError,match='truth_density'):
        validate_pairing(a,b)
