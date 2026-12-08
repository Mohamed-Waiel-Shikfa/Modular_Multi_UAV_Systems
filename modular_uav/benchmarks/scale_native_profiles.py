"""Thread-separated native stack sampling outside Python's profiler hooks."""
import csv
import html
import json
import re
from collections import defaultdict
from pathlib import Path
from modular_uav.benchmarks.scalability import launch
from modular_uav.benchmarks.protocol import inherited_spec


def stack_costs(path):
    data=json.loads(path.read_text());frames=data['shared']['frames'];rows=[]
    for thread in data['profiles']:
        own=defaultdict(float);inclusive=defaultdict(float)
        weights=thread.get('weights',[1.]*len(thread['samples']))
        for stack,weight in zip(thread['samples'],weights):
            if not stack: continue
            own[stack[-1]]+=weight
            for frame in set(stack): inclusive[frame]+=weight
        for i,seconds in inclusive.items():
            f=frames[i]
            rows.append(dict(thread=thread['name'],function=f['name'],file=f.get('file',''),line=f.get('line',''),
                             self_sampled_s=own[i],inclusive_sampled_s=seconds,unit=thread['unit']))
    with path.with_suffix('.stacks.csv').open('w') as f:
        w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)


def collect(folder,timing):
    folder=Path(folder);output=folder/'profiles-native';output.mkdir(exist_ok=True)
    root=Path(timing[0]['checkout']);records=[];cards=[]
    counts={r['modules'] for r in timing}
    primary=timing[0].get('profile_count',64)
    for n in sorted({max(counts)} | ({primary} if primary in counts else set())):
        for backend in sorted({r['backend'] for r in timing}):
            template=next(r for r in timing if (r['modules'],r['backend'],r['variant'])==(n,backend,'centralised-threads'))
            links=[];quality=[]
            for form in ('flamegraph','speedscope'):
                spec=inherited_spec(template)
                spec.update(ticks=template.get('profile_ticks',96) if n==primary else template['ticks'],kind='profile',repeat='native-'+form,profiler='native',native_format=form)
                r=launch(root,output,spec,True);records.append(r);p=Path(r['profile_path'])
                match=re.search(r'Samples:\s*(\d+)\s+Errors:\s*(\d+)',p.with_suffix('.log').read_text())
                if match:
                    r['native_reported_samples'],r['native_unwind_errors']=map(int,match.groups())
                    quality.append(f'{form}: {match[1]} reported samples, {match[2]} unwind errors')
                if form=='flamegraph': links.append(('Interactive native/thread flame graph',p.name+'.native.svg'))
                else:
                    dest=Path(str(p)+'.speedscope.json');stack_costs(dest)
                    links.extend([('Speedscope thread timelines',dest.name),('Per-thread sampled stack costs CSV',dest.with_suffix('.stacks.csv').name)])
            cards.append(f'<article><h2>{html.escape(backend)} · {n} modules · {template["workers"]} threads</h2><ul>'+''.join(f'<li><a href="{u}">{l}</a></li>' for l,u in links)+'</ul><p>'+'<br>'.join(quality)+'</p></article>')
    (output/'profiles.json').write_text(json.dumps(records,indent=2))
    (output/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Native and thread profiles</title><style>body{font:16px system-ui;max-width:1100px;margin:40px auto;padding:20px;background:#f6f8fc;color:#20314a}main{display:grid;grid-template-columns:1fr 1fr;gap:20px}article{background:white;padding:20px;border:1px solid #dce4ef;border-radius:12px}h2{font-size:18px}li{margin:12px}p{line-height:1.6}a{color:#176ba0}</style><h1>Native and individual-thread stack profiles</h1><p>py-spy samples at 250 Hz, with native frames, separate thread identities and idle/wait stacks included. These separate recordings cover the complete worker process: imports, setup, warm-up, the measured compute window and shutdown. The compute horizon is 96 ticks at 64 modules and 48 ticks at 256. None of these instrumented results enters benchmark timing summaries. The flame graph aggregates stacks; the Speedscope file preserves per-thread sampled timelines. Sample weights are wall time, including waits, and are not CPU time. Summing across threads does not give process elapsed time. Native symbol availability limits frame resolution.</p><p>This Python build records cross-thread events in a main cProfile instance, making threaded cumulative totals inconsistent. Threaded cProfile attempts are excluded; the single-threaded cProfile tables and owner-thread pyinstrument charts are retained.</p><p><a href="../index.html">Study overview</a> · <a href="../REPORT.md">Full report</a></p><main>'+''.join(cards)+'</main>')
