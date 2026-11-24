"""Archive-only 60-second locational-cost and augmented comparison figures."""
from pathlib import Path
import sys
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
if __package__ in {None, ''}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation.publication_fonts import configure_publication_fonts
from evaluation.comparison_io import load_archive, FOUR_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND, THREE_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND
from evaluation.evaluate_four_method_comparison import _bootstrap_mean_ci
from evaluation.plot_four_method_comparison import METHODS, LABELS, COLORS, LINESTYLES

PAIR_FIELDS = ('seeds', 'query_points', 'integration_weights', 'truth_density',
               'truth_field_grid', 'free_mask', 'map_grid',
               'initial_aerial_states', 'initial_ground_states')


def validate_pairing(first, second):
    for key in PAIR_FIELDS:
        if not np.array_equal(first[key], second[key]):
            raise ValueError(f'Cannot overlay unmatched scenarios: {key}')


def common_window(first, second, duration=60.0):
    masks = [np.asarray(t) <= duration + 1e-9 for t in (first, second)]
    times = [np.asarray(t)[mask] for t, mask in zip((first, second), masks)]
    if not np.array_equal(*times) or not np.isclose(times[0][-1], duration):
        raise ValueError('Archives must share the complete requested time window')
    return times[0], masks


def main(four_root=Path('output/four_method_comparison_90s'),
         proposed_root=None, out_root=None,
         full_root=Path('output/aerial_full_visibility_comparison_60s')):
    """Overlay the full-aerial run on a four-method evaluated archive.

    ``four_root`` holds evaluated.npz; ``proposed_root`` (default ``four_root``)
    holds multifidelity/raw.npz used for the pairing check, which lets the noisy
    baseline set (no copy of the proposed archive) reuse the original one;
    ``out_root`` (default ``four_root``) receives the plots; ``full_root`` holds
    the full-aerial-visibility run (evaluated.npz and multifidelity/raw.npz).
    """
    configure_publication_fonts()
    four_root = Path(four_root)
    proposed_root = four_root if proposed_root is None else Path(proposed_root)
    out_root = four_root if out_root is None else Path(out_root)
    full_root = Path(full_root)
    _, four = load_archive(four_root / 'evaluated.npz', expected_kind=FOUR_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND)
    from evaluation.multifidelity_parameter_sweep import EVALUATED_KIND
    _, full = load_archive(full_root / 'evaluated.npz', expected_kind=EVALUATED_KIND)
    full['coverage'] = full['coverage'][None, ...]
    full['locational_cost'] = full['locational_cost'][None, ...]
    with np.load(proposed_root / 'multifidelity/raw.npz') as first, np.load(full_root / 'multifidelity/raw.npz') as second:
        validate_pairing(first, second)
        if float(second['ground_sensing_range']) != float(first['ground_sensing_range']):
            raise ValueError('Ground sensing ranges must match for aerial-only comparison')
        diagonal = np.ptp(second['query_points'], axis=0)
        if float(second['aerial_sensing_range']) < np.linalg.norm(diagonal):
            raise ValueError('Aerial range must cover the domain')
        ranges = {key: [float(first[key]), float(second[key])] for key in ('aerial_sensing_range','ground_sensing_range')}
    times, (four_mask, full_mask) = common_window(four['state_times'], full['state_times'])
    assert list(four['method_names']) == list(METHODS)
    assert np.array_equal(four['seeds'], full['seeds'])
    n = four['seeds'].size
    indices = np.random.default_rng(20260809).integers(0,n,size=(2000,n))
    styles = [(LABELS[m],COLORS[m],LINESTYLES[m]) for m in METHODS]
    extra = ('Proposed (full aerial visibility)', '#CC79A7', '-')

    def draw(ax, histories, labels):
        ci = _bootstrap_mean_ci(histories, indices)
        for h, bounds, (label,color,style) in zip(histories,ci,labels,strict=True):
            ax.plot(times,h.mean(axis=0),label=label,color=color,linestyle=style,lw=2.2)
            ax.fill_between(times,bounds[:,0],bounds[:,1],color=color,alpha=.13,linewidth=0)
        ax.set_xlim(0,60)
        ax.set_xlabel('Mission time [s]',fontsize=11)
        ax.tick_params(labelsize=10)
        ax.grid(alpha=.2)

    def save(fig, path):
        path.parent.mkdir(parents=True,exist_ok=True)
        for ext in ('.png','.pdf'):
            fig.savefig(path.with_suffix(ext),dpi=600,facecolor='white')
        plt.close(fig)
        print(path)

    fig, ax = plt.subplots(figsize=(3.5,3.1),layout='constrained')
    draw(ax,np.concatenate((full['locational_cost'][:,:,full_mask], four['locational_cost'][2:4,:,four_mask])),
         [('Proposed', '#0072B2','-'),('Rudolph [18]','#D55E00','-'),('Zhang [19]','#009E73','-')])
    ax.set_ylabel('Locational cost',fontsize=11)
    ax.legend(fontsize=9,frameon=False)
    save(fig,out_root/'plots/locational_cost_60s')

    cost = np.concatenate((four['locational_cost'][:,:,four_mask],full['locational_cost'][0:1,:,full_mask]),axis=0)
    fig, ax = plt.subplots(figsize=(3.5,3.5),layout='constrained')
    draw(ax,cost,styles+[extra])
    ax.set_ylabel('Locational cost',fontsize=11)
    fig.legend(*ax.get_legend_handles_labels(),loc='outside lower center',fontsize=9,frameon=False,ncol=1)
    save(fig,out_root/'plots/locational_cost_with_full_visibility_60s')

    fig, axes = plt.subplots(1,2,figsize=(7.16,3.3),layout='constrained')
    coverage = np.concatenate((four['coverage'][:,:,four_mask],full['coverage'][0:1,:,full_mask]),axis=0)
    for ax, histories, ylabel in zip(axes,(coverage,cost),('Coverage effectiveness','Locational cost')):
        draw(ax,histories,styles+[extra])
        ax.set_ylabel(ylabel,fontsize=11)
    fig.legend(*axes[0].get_legend_handles_labels(),loc='outside lower center',fontsize=9,frameon=False,ncol=3)
    save(fig,out_root/'plots/coverage_locational_cost_with_full_visibility_60s')
    report = {'sources':[str(four_root),str(full_root)],'duration':60,'episodes':int(n),
              'matched_scenario_arrays':list(PAIR_FIELDS),'sensing_ranges_original_and_full':ranges,
              'intervals':'Pointwise 95% episode bootstrap, 2000 resamples, seed 20260809',
              'protocol':'Only proposed aerial visibility changes; every condition retains ground sensing radius 5.',
              'mean_cost_at_60s':dict(zip([s[0] for s in styles+[extra]],cost[:,:,-1].mean(axis=1).tolist()))}
    (out_root/'plots/full_visibility_overlay_60s.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--four-root', type=Path, default=Path('output/four_method_comparison_90s'))
    parser.add_argument('--proposed-root', type=Path, default=None)
    parser.add_argument('--out-root', type=Path, default=None)
    parser.add_argument('--full-root', type=Path,
                        default=Path('output/aerial_full_visibility_comparison_60s'))
    arguments = parser.parse_args()
    main(arguments.four_root, arguments.proposed_root, arguments.out_root,
         arguments.full_root)
