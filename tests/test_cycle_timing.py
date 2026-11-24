import pytest
from docker.cycle_timing import CycleTimer


def test_duration_interval_and_failure():
    times = iter([1., 1.02, 1.15, 1.28])
    records = []
    timer = CycleTimer('uav_1', 'planner', .1, records.append,
                       monotonic=lambda: next(times), timestamp=lambda: 100., session='test')
    assert timer.wrap(lambda: 42)() == 42
    def fail():
        raise ValueError('failure')
    with pytest.raises(ValueError):
        timer.wrap(fail)()
    assert records[0]['interval_s'] is None
    assert records[0]['duration_s'] == pytest.approx(.02)
    assert records[1]['interval_s'] == pytest.approx(.15)
    assert records[1]['duration_s'] == pytest.approx(.13)
    assert records[1]['compute_overrun']
    assert records[1]['interval_excess_s'] == pytest.approx(.05)
    assert records[1]['failed']
    assert records[1]['sequence'] == 1


def test_bad_period():
    with pytest.raises(ValueError):
        CycleTimer('x', 'y', 0, lambda _: None)


def _clock(values):
    values = iter(values)
    return lambda: next(values)


def test_cpu_time_and_components_sum_to_duration():
    records = []
    # monotonic: start, span start, span end, end
    timer = CycleTimer('central', 'central_tick', .1, records.append,
                       monotonic=_clock([0., .01, .04, .05]), timestamp=lambda: 5.,
                       cpu_clock=_clock([1., 1.03]), session='s')

    def callback():
        with timer.span('gp_fit'):
            pass
        timer.add('posterior', .005)

    timer.wrap(callback)()
    record = records[0]
    assert record['duration_s'] == pytest.approx(.05)
    assert record['cpu_s'] == pytest.approx(.03)
    assert record['components']['gp_fit'] == pytest.approx(.03)
    assert record['components']['posterior'] == pytest.approx(.005)
    assert record['components']['other'] == pytest.approx(.015)
    assert sum(record['components'].values()) == pytest.approx(record['duration_s'])


def test_no_components_key_without_reports_and_components_reset_each_cycle():
    records = []
    timer = CycleTimer('uav_1', 'sampling', .5, records.append,
                       monotonic=_clock([0., .1, 1., 1.2]), timestamp=lambda: 0.,
                       cpu_clock=_clock([0., 0., 0., 0.]), session='s')
    first = timer.wrap(lambda: timer.add('ingest', .05))
    first()
    timer.wrap(lambda: None)()
    assert 'components' in records[0]
    assert 'components' not in records[1]


def test_component_validation_and_outside_callback():
    timer = CycleTimer('x', 'y', 1., lambda _: None)
    with pytest.raises(RuntimeError):
        timer.add('a', .1)
    for name, seconds in (('other', .1), ('', .1), ('a', -1.), ('a', float('nan'))):
        with pytest.raises(ValueError):
            timer.wrap(lambda: timer.add(name, seconds))()


def test_wrapped_callable_exposes_timer():
    timer = CycleTimer('x', 'y', 1., lambda _: None)
    assert timer.wrap(lambda: None).timer is timer


def test_counts_are_attached_only_when_reported():
    records = []
    timer = CycleTimer('central', 'central_tick', .1, records.append, session='s')
    timer.wrap(lambda: timer.count('pending', 31))()
    timer.wrap(lambda: None)()
    assert records[0]['counts'] == {'pending': 31}
    assert 'counts' not in records[1]
    with pytest.raises(RuntimeError):
        timer.count('pending', 1)
