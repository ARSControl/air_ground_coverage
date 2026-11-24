from docker.plot_cycle_timing import summarize


def test_sessions_gaps_duplicates_and_statistics():
    rows = [dict(vehicle_id='uav_1', loop='planner', session='a', sequence=i,
                 duration_s=d, interval_s=.5, period_s=.5, failed=False)
            for i,d in [(0,.1),(2,.6)]]
    stats = summarize(rows+rows[:1])['uav_1/planner']
    assert stats['cycles'] == 2
    assert stats['missing_between_observed_sequences'] == 1
    assert stats['compute_overruns'] == 1
    assert stats['duration_s']['max'] == .6
    assert summarize({} for _ in []) == {}


def test_report_export_roundtrip(tmp_path):
    import json
    from docker.cycle_timing import CycleTimer
    from docker.plot_cycle_timing import main
    rows = []
    clock = iter([1.,1.02,1.5,1.53])
    timer = CycleTimer('uav_1','planner',.5,rows.append,monotonic=lambda: next(clock),
                       timestamp=lambda: 100., session='test')
    timer.wrap(lambda: None)()
    timer.wrap(lambda: None)()
    report=tmp_path/'run.json'
    report.write_text(json.dumps({'scenario_hash':'test'}))
    report.with_suffix('.events.jsonl').write_text(''.join(json.dumps({'topic':'cycle_timing','data':dict(r,scenario_hash='test')})+'\n' for r in rows))
    main([str(report),'--output',str(tmp_path/'timing.png')])
    assert (tmp_path/'timing.png').is_file()
    assert len((tmp_path/'timing.csv').read_text().splitlines()) == 3
    stats=json.loads((tmp_path/'timing.json').read_text())
    assert stats['uav_1/planner']['cycles'] == 2
