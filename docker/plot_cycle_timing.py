"""Export recorded callback timings to CSV, JSON statistics and a PNG."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def unique(rows):
    seen = set()
    for row in rows:
        key = tuple(row[k] for k in ('vehicle_id', 'loop', 'session', 'sequence'))
        if key not in seen:
            seen.add(key)
            yield row


def distribution(values):
    values = np.asarray(values, dtype=float)
    return dict(mean=float(values.mean()), p50=float(np.percentile(values,50)),
                p95=float(np.percentile(values,95)), p99=float(np.percentile(values,99)),
                max=float(values.max())) if len(values) else None


def summarize(rows):
    groups = {}
    for row in unique(rows):
        groups.setdefault(row['vehicle_id']+'/'+row['loop'], []).append(row)
    result = {}
    for name, group in groups.items():
        sessions = {}
        for row in group:
            sessions.setdefault(row['session'], set()).add(row['sequence'])
        result[name] = dict(cycles=len(group), sessions=len(sessions),
            missing_between_observed_sequences=sum(max(s)-min(s)+1-len(s) for s in sessions.values()),
            compute_overruns=sum(r['duration_s'] > r['period_s'] for r in group),
            interval_overruns=sum(r['interval_s'] is not None and r['interval_s'] > r['period_s'] for r in group),
            callback_exceptions=sum(r['failed'] for r in group),
            duration_s=distribution([r['duration_s'] for r in group]),
            interval_s=distribution([r['interval_s'] for r in group if r['interval_s'] is not None]))
    return result


def render(rows, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    stats = summarize(rows)
    fig, axes = plt.subplots(len(stats), 2, figsize=(13, max(3, 2.6*len(stats))), squeeze=False)
    origin = min(r['timestamp'] for r in rows)
    for (name, summary), pair in zip(stats.items(), axes):
        group = [r for r in rows if r['vehicle_id']+'/'+r['loop'] == name]
        for ax, key, title in zip(pair, ('duration_s','interval_s'), ('Computation duration', 'Start-to-start interval')):
            valid = [r for r in group if r[key] is not None]
            ax.scatter([r['timestamp']-origin for r in valid], [1000*r[key] for r in valid], s=4)
            for period in sorted({r['period_s'] for r in group}):
                ax.axhline(1000*period, color='red', linestyle='--', linewidth=.8)
            ax.set(title=name+' — '+title, xlabel='Recorded time (s)', ylabel='ms')
            ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(output, dpi=140)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--output', type=Path, required=True, help='PNG path; CSV and JSON use same stem')
    args = parser.parse_args(argv)
    report = json.loads(args.report.read_text())
    rows = []
    with args.report.with_suffix('.events.jsonl').open() as stream:
        for line in stream:
            if not line.strip():
                continue
            event = json.loads(line)
            if event['topic'] == 'cycle_timing':
                row = event['data']
                if row.get('scenario_hash') != report['scenario_hash']:
                    raise ValueError('timing scenario hash does not match report')
                rows.append(row)
    rows = list(unique(rows))
    if not rows:
        raise ValueError('No cycle timing records: rebuild runtime images and record a new run')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.with_suffix('.json').write_text(json.dumps(summarize(rows), indent=2)+'\n')
    keys = ['vehicle_id','loop','session','sequence','timestamp','period_s','duration_s',
            'interval_s','interval_excess_s','compute_overrun','failed','scenario_hash']
    with args.output.with_suffix('.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)
    render(rows, args.output)


if __name__ == '__main__':
    main()
