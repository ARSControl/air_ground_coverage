"""Deterministic contracts for additive noise on the baselines' measurements."""

from __future__ import annotations

import numpy as np
import pytest

from evaluation.baseline_measurements import (
    BaselineMeasurementSettings,
    NoisyFieldMeasurement,
    sensing_due,
    settings_from_resolved_configs,
)


def _settings(**overrides) -> BaselineMeasurementSettings:
    values = dict(
        low_noise_variance=0.04,
        high_noise_variance=0.001,
        low_sensor_period=0.5,
        high_sensor_period=0.5,
    )
    values.update(overrides)
    return BaselineMeasurementSettings(**values)


def test_noise_has_the_configured_variance_per_fidelity() -> None:
    field = np.full(200_000, 5.0)
    measurement = NoisyFieldMeasurement(_settings(), seed=1, dt=0.1)
    low, high = measurement.low(field, 0), measurement.high(field, 0)
    assert np.var(low) == pytest.approx(0.04, rel=0.05)
    assert np.var(high) == pytest.approx(0.001, rel=0.05)
    assert np.mean(low) == pytest.approx(5.0, abs=0.005)


def test_readings_refresh_at_the_sensing_period_and_are_held_between() -> None:
    field = np.full(50, 1.0)
    measurement = NoisyFieldMeasurement(_settings(), seed=2, dt=0.1)
    readings = [measurement.high(field, step).copy() for step in range(11)]
    for step in (1, 2, 3, 4):
        np.testing.assert_array_equal(readings[step], readings[0])
    assert not np.array_equal(readings[5], readings[0])
    for step in (6, 7, 8, 9):
        np.testing.assert_array_equal(readings[step], readings[5])
    assert not np.array_equal(readings[10], readings[5])


def test_readings_are_seed_deterministic_and_streams_are_independent() -> None:
    field = np.linspace(0.0, 1.0, 40)
    first = NoisyFieldMeasurement(_settings(), seed=3, dt=0.1)
    again = NoisyFieldMeasurement(_settings(), seed=3, dt=0.1)
    other = NoisyFieldMeasurement(_settings(), seed=4, dt=0.1)
    np.testing.assert_array_equal(first.low(field, 0), again.low(field, 0))
    assert not np.array_equal(first.low(field, 0), other.low(field, 0))
    # drawing HIGH must not change the LOW stream
    lone = NoisyFieldMeasurement(_settings(), seed=3, dt=0.1)
    mixed = NoisyFieldMeasurement(_settings(), seed=3, dt=0.1)
    mixed.high(field, 0)
    np.testing.assert_array_equal(lone.low(field, 0), mixed.low(field, 0))


def test_readings_are_nonnegative_and_zero_variance_is_exact() -> None:
    field = np.zeros(1000)
    noisy = NoisyFieldMeasurement(_settings(), seed=5, dt=0.1).low(field, 0)
    assert np.all(noisy >= 0.0) and np.any(noisy > 0.0)
    exact = NoisyFieldMeasurement(
        _settings(low_noise_variance=0.0), seed=5, dt=0.1
    ).low(np.linspace(0, 1, 10), 0)
    np.testing.assert_array_equal(exact, np.linspace(0, 1, 10))


def test_sensing_cadence_matches_the_proposed_method_period() -> None:
    assert [step for step in range(12) if sensing_due(step, 0.1, 0.5)] == [0, 5, 10]


def test_settings_are_read_from_the_archived_proposed_method_config() -> None:
    config = {
        "multifidelity": {
            "low_noise_variance": 0.04,
            "high_noise_variance": 0.001,
            "aerial_sensor_period": 0.5,
            "ground_sensor_period": 0.25,
        }
    }
    settings = settings_from_resolved_configs(config)
    assert settings.as_metadata() == {
        "low_noise_variance": 0.04,
        "high_noise_variance": 0.001,
        "low_sensor_period": 0.5,
        "high_sensor_period": 0.25,
    }


def test_invalid_settings_are_rejected() -> None:
    with pytest.raises(ValueError, match="noise_variance"):
        _settings(low_noise_variance=-1.0)
    with pytest.raises(ValueError, match="period"):
        _settings(high_sensor_period=0.0)
