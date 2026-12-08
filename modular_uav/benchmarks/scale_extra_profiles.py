"""Supplement the 64-module profiles with cached/threaded profiles at the largest size."""
import html
import json
from pathlib import Path
from modular_uav.benchmarks.scalability import launch
from modular_uav.benchmarks.profiling import call_tables
from modular_uav.benchmarks.protocol import inherited_spec


def collect(folder, timing):
    folder=Path(folder);n=max(r['modules'] for r in timing);root=Path(timing[0]['checkout'])
    output=folder/'profiles-largest';output.mkdir(exist_ok=True)
    records=[];cards=[]
    for b in sorted(set(r['backend'] for r in timing)):
        for v in ('centralised-optimised','centralised-threads'):
            template=next(r for r in timing if r['backend']==b and r['variant']==v and r['modules']==n)
            links=[]
            for mode in (('sampling',) if v=='centralised-threads' else ('cprofile','sampling')):
                spec=inherited_spec(template);spec.update(ticks=template['ticks'],kind='profile',repeat=mode,profiler=mode)
                r=launch(root,output,spec,True);records.append(r);p=Path(r['profile_path'])
                if mode=='cprofile':
                    call_tables([p.with_suffix('.pstats')],p)
                    links += [('Call costs',p.with_suffix('.txt').name),('Costs CSV',p.with_suffix('.calls.csv').name),('Caller/callee edges',p.with_suffix('.edges.csv').name)]
                    work=p.parent/(p.name+'-math-workers')
                    stats=[f for f in work.glob('*.pstats') if f.stat().st_mtime_ns>=Path(r['result_path']).stat().st_mtime_ns] if work.exists() else []
                    if stats:
                        target=p.parent/(p.name+'-math-aggregate');call_tables(stats,target);links.append(('Thread math costs',target.with_suffix('.txt').name))
                else:
                    links += [('Interactive flame chart',p.with_suffix('.html').name),('Speedscope recording',p.with_suffix('.speedscope.json').name)]
            cards.append(f'<article><h2>{html.escape(b)} · {html.escape(v)}</h2><ul>'+''.join(f'<li><a href="{url}">{label}</a></li>' for label,url in links)+'</ul></article>')
    (output/'profiles.json').write_text(json.dumps(records,indent=2))
    (output/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Largest assembly profiles</title><style>body{font:16px system-ui;max-width:1100px;margin:40px auto;padding:20px;background:#f6f8fc;color:#20314a}main{display:grid;grid-template-columns:1fr 1fr;gap:20px}article{background:white;padding:20px;border:1px solid #dce4ef;border-radius:12px}h2{font-size:18px}li{margin:12px}a{color:#176ba0}</style>'+f'<h1>{n}-module cached/threaded profiling</h1><p>Separate instrumented windows with the same physical horizon as the timing trials. These recordings are excluded from timing summaries. Native internals appear at their Python bindings. Threaded deterministic attempts are excluded due to cross-thread profiler interference in this Python build; see the <a href="../profiles-native/index.html">native/per-thread atlas</a> for threaded stack evidence. Validity failures remain in the raw JSON.</p><p><a href="../index.html">Study overview</a> · <a href="../profiles/index.html">64-module atlas</a></p><main>'+''.join(cards)+'</main>')
