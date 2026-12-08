"""Follow-up controls isolating batched physics and MPI overhead at nine modules."""
import csv
import json
import os
import random
import subprocess
import sys
from pathlib import Path
import numpy as np


def run(root, output, primary, repeats=3, seed=21112026):
    root, output = Path(root), Path(output)
    folder = output / 'ablations'
    folder.mkdir(exist_ok=True)
    originals = [r for r in primary if r['repeat'] == 0 and r['circle_max_m'] is not None and r['variant'] == 'centralised-regular']
    if not originals:
        return
    settings = [('centralised-regular', 'centralised', 'regular'),
                ('centralised-optimised-serial', 'centralised', 'optimised'),
                ('distributed-optimised-serial', 'distributed', 'optimised'),
                ('decentralised-optimised-serial', 'decentralised', 'optimised')]
    results = []
    rng = random.Random(seed)
    for rep in range(-1, repeats):
        work = [(r, s) for r in originals for s in settings]
        rng.shuffle(work)
        for original, (variant, controller, physics) in work:
            stem = f"{original['backend']}-{variant}-{rep}"
            print('Ablation', stem, flush=True)
            checkout = original['checkout'] if variant == 'centralised-regular' else str(root)
            spec = dict(scenario=original['scenario'], case=original['case'], backend=original['backend'],
                        variant=variant, controller=controller, physics_implementation=physics,
                        executor='serial', workers=original['workers'],controller_workers=original.get('controller_workers',original['workers']),
                        physics_workers=original.get('physics_workers',original['workers']),repeat=rep, checkout=checkout,
                        config_overrides=original.get('config_overrides',{}),sample_ms=original.get('sample_ms',1.0),
                        trace_path=str(folder / (stem + '.npz')), result_path=str(folder / (stem + '.json')))
            env = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'}
            with (folder / (stem + '.log')).open('w') as log:
                subprocess.run([sys.executable, '-c', 'import runpy;runpy.run_path(' + repr(str(root / 'modular_uav/benchmarks/worker.py')) +
                                ",run_name='__main__')", json.dumps(spec)], cwd=checkout, env=env, check=True,
                               stdout=log, stderr=subprocess.STDOUT, timeout=600)
            result = json.loads(Path(spec['result_path']).read_text())
            if rep >= 0:
                results.append(result)
                (folder / 'results.json').write_text(json.dumps(results, indent=2))
    keys = [k for k, v in results[0].items() if not isinstance(v, (dict, list))]
    with (folder / 'results.csv').open('w') as f:
        w=csv.DictWriter(f, keys, extrasaction='ignore');w.writeheader();w.writerows(results)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    names = [s[0] for s in settings]
    labels = ['Centralised\nregular', 'Centralised\nbatched physics', 'Distributed\nbatched physics', 'Decentralised\nbatched physics']
    colors = ['#596579', '#24875e', '#2878b5', '#dd8452']
    backends = sorted(set(r['backend'] for r in results))
    fig, axs = plt.subplots(2, len(backends), figsize=(6*len(backends), 7.6), squeeze=False)
    lines = ['\n## Follow-up: isolate physics and parallel overhead\n\n',
             'These later, separate nine-module circle trials use **serial execution throughout**. '
             f'The original centralised/regular checkout is rerun as their control. One warm-up and {repeats} timed flights per case; '
             'no profiler is enabled. MPI variants remain in the primary comparison.\n\n',
             '| Backend | Controller | Physics | Wall s | Tick ms | Speedup | RMSE cm | Passed |\n',
             '|---|---|---|---:|---:|---:|---:|---:|\n']
    for col, backend in enumerate(backends):
        base = np.median([r['step_ms'] for r in results if r['backend'] == backend and r['variant'] == names[0]])
        for j, name in enumerate(names):
            rr = [r for r in results if r['backend'] == backend and r['variant'] == name]
            ticks = [r['step_ms'] for r in rr]
            error = [r['tracking_rmse_m']*100 for r in rr]
            speed = base / np.median(ticks)
            axs[0,col].bar(j, np.median(ticks), color=colors[j], width=.65)
            axs[0,col].plot([j]*len(ticks), ticks, 'o', ms=3, color='#17253d')
            axs[0,col].text(j,max(ticks)*1.04,f'{speed:.2f}×',ha='center',fontsize=9)
            axs[1,col].bar(j,np.median(error),color=colors[j],width=.65)
            axs[1,col].plot([j]*len(error),error,'o',ms=3,color='#17253d')
            lines.append(f"| {backend} | {rr[0]['controller']} | {rr[0]['physics_implementation']} | "
                         f"{np.median([r['wall_s'] for r in rr]):.2f} | {np.median(ticks):.3f} | {speed:.2f}× | "
                         f"{np.median(error):.3f} | {sum(r['exit_code']==0 for r in rr)}/{len(rr)} |\n")
        axs[0,col].set_title(backend.title(), fontweight='bold')
        axs[0,col].set_ylabel('Compute time per tick (ms)')
        axs[1,col].set_ylabel('Trajectory RMSE (cm)')
        for ax in axs[:,col]:
            ax.set_xticks(range(len(names)),labels,fontsize=9)
            ax.spines[['top','right']].set_visible(False)
            ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True);ax.margins(y=.18)
    fig.suptitle('Physics batching helps without changing the controller',fontsize=17,fontweight='bold')
    fig.tight_layout(h_pad=2)
    fig.savefig(output/'ablation.png',dpi=190,bbox_inches='tight')
    fig.savefig(output/'ablation.svg',bbox_inches='tight')
    plt.close(fig)
    lines.append('\n![Serial execution follow-up](ablation.png)\n')
    with (output/'REPORT.md').open('a') as f:
        f.write(''.join(lines))
    (folder/'manifest.json').write_text(json.dumps(dict(revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),
                                                       baseline_revision=json.loads((output/'manifest.json').read_text())['baseline_revision'],
                                                       order_seed=seed, repeats=repeats, warmups=1,
                                                       note='Follow-up measurements taken after primary timing and profiling; all serial.'),indent=2))
    print('Ablation comparisons complete',flush=True)
    return int(any(r['exit_code'] != 0 for r in results))
