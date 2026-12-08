"""Data-derived conclusions and trajectory equivalence evidence for the report."""
import csv
from pathlib import Path
import numpy as np


def findings(folder, meta, timing, accuracy, flights, kernels):
    records=[]
    for kind,rows in [('timing',timing),('accuracy',accuracy),('full-flight',flights)]:
        baseline='centralised-optimised' if kind=='accuracy' else 'centralised-regular'
        candidates=['centralised-threads'] if kind=='accuracy' else ['centralised-optimised','centralised-threads']
        for ref in rows:
            if ref['variant']!=baseline: continue
            for variant in candidates:
                other=next((r for r in rows if (r['backend'],r['modules'],r['repeat'],r['variant'])==
                            (ref['backend'],ref['modules'],ref['repeat'],variant)),None)
                if other is None: continue
                with np.load(ref['trace_path']) as a,np.load(other['trace_path']) as b:
                    key='position_0' if kind=='full-flight' else 'position'
                    difference=float(np.max(np.abs(a[key]-b[key]))) if a[key].shape==b[key].shape else float('nan')
                records.append(dict(kind=kind,backend=ref['backend'],modules=ref['modules'],repeat=ref['repeat'],
                                    baseline=baseline,candidate=variant,max_com_coordinate_difference_m=difference,
                                    rmse_difference_m=abs(ref['tracking_rmse_m']-other['tracking_rmse_m']),
                                    slot_max_difference_m=abs(ref['slot_max_m']-other['slot_max_m']),
                                    identical_checks=(ref['checks']==other['checks']) if kind!='full-flight' else
                                    [m['checks'] for m in ref['logs']]==[m['checks'] for m in other['logs']]))
    with (folder/'trajectory-equivalence.csv').open('w') as f:
        w=csv.DictWriter(f,list(records[0]));w.writeheader();w.writerows(records)
    largest=max(meta['counts'])
    lines=['## Findings at a glance\n\n',
           f'The sweep contains **{len(timing)} timing trials, {len(accuracy)} accuracy runs of {meta["accuracy_s"]:g} s and {len(flights)} complete missions**, across {min(meta["counts"])}–{largest} modules.\n\n']
    local={r['variant'] for r in timing if r['controller']!='centralised'}
    wins=[]
    for v in sorted(local):
        implementation=next(r['physics_implementation'] for r in timing if r['variant']==v)
        baseline='centralised-regular' if implementation=='regular' else 'centralised-optimised'
        for b in meta['backends']:
            for n in meta['counts']:
                aa=[r['step_ms'] for r in timing if (r['backend'],r['modules'],r['variant'])==(b,n,baseline)]
                bb=[r['step_ms'] for r in timing if (r['backend'],r['modules'],r['variant'])==(b,n,v)]
                if aa and bb and max(bb)<min(aa): wins.append(f'{b}/{v}/{n}')
    if local:
        lines.append(('Matched-physics controller repetition-range wins: '+', '.join(wins) if wins else
                      f'No matched-physics controller compute crossover was established through {largest} tested modules.')+'\n\n')
    lines += ['The table gives median compute per tick; the speedup is regular divided by cached serial. A dagger flags a failed centralised short-window check.\n\n',
              '| Modules | Backend | Regular ms | Cached serial ms | Cached + threads ms | Serial speedup |\n|---:|---|---:|---:|---:|---:|\n']
    for n in meta['counts']:
        for b in meta['backends']:
            values=[float(np.median([r['step_ms'] for r in timing if (r['backend'],r['modules'],r['variant'])==(b,n,v)]))
                    for v in ('centralised-regular','centralised-optimised','centralised-threads')]
            invalid=any(r['exit_code'] for r in timing if r['backend']==b and r['modules']==n and r['controller']=='centralised')
            lines.append(f'| {n}{" †" if invalid else ""} | {b} | {values[0]:.3f} | {values[1]:.3f} | {values[2]:.3f} | {values[0]/values[1]:.2f}× |\n')
    lines.append('\nA timing win is not a flight-validity result. Full repetition-range comparisons and all failed checks are retained below.\n\n')
    if accuracy:
        lines.append('Long-response passing counts (not assumed to form a monotone stability boundary):\n\n')
        for b,v in sorted({(r['backend'],r['variant']) for r in accuracy}):
            counts=[str(r['modules']) for r in accuracy if r['backend']==b and r['variant']==v and r['exit_code']==0]
            lines.append(f'- {b} / {v}: '+(', '.join(counts) or 'None')+'\n')
    lines.append('\nTrajectory comparisons against the existing simulation (not physical UAV validation):\n\n')
    for kind,label in [('timing','Short-window regular versus optimised/threaded'),('accuracy','Long-response serial versus threaded'),('full-flight','Complete-flight regular versus optimised/threaded')]:
        rr=[r for r in records if r['kind']==kind]
        if rr:lines.append(f'- {label}: maximum centre-coordinate difference {max(r["max_com_coordinate_difference_m"] for r in rr):.3g} m.\n')
    lines.append('\nSee [trajectory equivalence evidence](trajectory-equivalence.csv).\n\n')
    return ''.join(lines)
