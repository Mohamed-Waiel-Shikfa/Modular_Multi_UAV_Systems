"""Plots, crossover tables and a portable atlas for the extended scaling study."""
import csv
import html
import json
import re
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from modular_uav.benchmarks.scalability import CENTRAL,VARIANTS

COLORS={'centralised-regular':'#596579','centralised-optimised':'#21845f','centralised-threads':'#a250aa',
        'distributed-regular-mpi':'#2878b5','decentralised-regular-mpi':'#dc824a',
        'distributed-optimised-mpi':'#2878b5','decentralised-optimised-mpi':'#dc824a',
        'distributed-optimised-serial':'#218a9c','decentralised-optimised-serial':'#c25771'}
LABELS={'centralised-regular':'Centralised · regular','centralised-optimised':'Centralised · cached serial',
        'centralised-threads':'Centralised · cached + 4 threads',
        'distributed-regular-mpi':'Distributed · MPI','decentralised-regular-mpi':'Decentralised · MPI',
        'distributed-optimised-mpi':'Distributed · MPI','decentralised-optimised-mpi':'Decentralised · MPI',
        'distributed-optimised-serial':'Distributed · serial','decentralised-optimised-serial':'Decentralised · serial'}
BRAND={'mujoco':'MuJoCo','pybullet':'PyBullet'}


def render(folder):
    folder=Path(folder)
    load=lambda name: json.loads((folder/(name+'.json')).read_text()) if (folder/(name+'.json')).exists() else []
    rows,accuracy,flights,kernels,profiles,memory=map(load,('results','accuracy','full-flights','kernels','profiles','memory'))
    meta=load('manifest');LABELS['centralised-threads']=f"Centralised · cached + {meta['workers']} threads";counts=sorted(set(r['modules'] for r in rows));backends=sorted(set(r['backend'] for r in rows))
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                         'figure.facecolor':'#fafbfd','axes.facecolor':'#fafbfd','grid.alpha':.18,'axes.titleweight':'bold','savefig.facecolor':'#fafbfd'})
    def save(fig,name):
        fig.savefig(folder/(name+'.png'),dpi=185,bbox_inches='tight');fig.savefig(folder/(name+'.svg'),bbox_inches='tight');plt.close(fig)
    def group(n,b,v): return [r for r in rows if (r['modules'],r['backend'],r['variant'])==(n,b,v)]
    def line(ax,b,v,key='step_ms',ratio=None):
        sets=[group(n,b,v) for n in counts]
        if not all(sets): return
        med=np.array([np.median([r[key] for r in rr]) for rr in sets]);lo=np.array([min(r[key] for r in rr) for rr in sets]);hi=np.array([max(r[key] for r in rr) for rr in sets])
        if ratio:
            base=np.array([np.median([r[key] for r in group(n,b,ratio)]) for n in counts]);med=base/med;lo,hi=base/hi,base/lo
        ax.plot(counts,med,'o--' if v.endswith('mpi') else 'o-',color=COLORS[v],label=LABELS[v],lw=1.7)
        ax.fill_between(counts,lo,hi,color=COLORS[v],alpha=.11)
        for n,y,rr in zip(counts,med,sets):
            invalid=any(r['exit_code'] for r in rr)
            if ratio: invalid=invalid or any(r['exit_code'] for r in group(n,b,ratio))
            if invalid: ax.plot(n,y,'x',ms=12,mew=1.8,color='#b5273b')
    fig,axs=plt.subplots(2,len(backends),figsize=(6.3*len(backends),7.7),squeeze=False)
    for col,b in enumerate(backends):
        for v in CENTRAL: line(axs[0,col],b,v)
        for v in CENTRAL[1:]: line(axs[1,col],b,v,ratio=CENTRAL[0])
        axs[0,col].set(title=BRAND[b],ylabel='Compute / tick (ms)',yscale='log')
        axs[1,col].set(ylabel='Speed relative to regular centralised',xlabel='Modules',xscale='log')
        axs[1,col].axhline(1,color='#596579',ls=':',lw=1)
        for ax in axs[:,col]:
            ax.set_xscale('log');ax.set_xticks(counts,[str(n) for n in counts]);ax.grid();ax.legend(frameon=False,fontsize=8)
    fig.suptitle('Centralised compute: exact optimisation and threading',fontsize=17,fontweight='bold')
    fig.text(.05,.01,f'{meta["repeats"]} repetitions; bands show min–max, not confidence intervals. Red ×: a short-window validity check failed.',fontsize=9)
    fig.tight_layout(rect=(0,.035,1,.96));save(fig,'centralised-scaling')
    fig,axs=plt.subplots(3,len(backends),figsize=(6.3*len(backends),10.5),squeeze=False)
    for col,b in enumerate(backends):
        for v in ('distributed-regular-mpi','decentralised-regular-mpi'): line(axs[0,col],b,v,ratio='centralised-regular')
        for v in ('distributed-optimised-serial','decentralised-optimised-serial','distributed-optimised-mpi','decentralised-optimised-mpi'):
            line(axs[1,col],b,v,ratio='centralised-regular')
            line(axs[2,col],b,v,ratio='centralised-optimised')
        axs[0,col].set_title(BRAND[b]+' · all regular physics')
        axs[1,col].set_title('Optimised local variants vs regular centralised')
        axs[1,col].set_yscale('log')
        axs[2,col].set_title('All optimised physics: architecture comparison')
        for ax in axs[:,col]:
            ax.set(xscale='log',xlabel='Modules',ylabel='Speed relative to centralised baseline')
            ax.set_xticks(counts,[str(n) for n in counts]);ax.axhline(1,color='#596579',ls=':',lw=1);ax.grid()
            if ax.get_legend_handles_labels()[0]: ax.legend(frameon=False,fontsize=8)
            else: ax.text(.5,.5,'No local variants selected',transform=ax.transAxes,ha='center',color='#596579')
    fig.suptitle('Does local control overtake centralised control?',fontsize=17,fontweight='bold')
    fig.text(.05,.01,'Above 1 is faster. Middle row changes physics too; top/bottom match physics. Red ×: either comparison window failed a check.',fontsize=9)
    fig.tight_layout(rect=(0,.04,1,.96));save(fig,'controller-crossovers')
    # The crossover CSV makes numerical evidence and validity explicit at every count.
    cross=[]
    comparisons=[('centralised-regular',v) for v in CENTRAL[1:]+['distributed-regular-mpi','decentralised-regular-mpi']]
    comparisons += [('centralised-regular',v) for v in ('distributed-optimised-serial','decentralised-optimised-serial','distributed-optimised-mpi','decentralised-optimised-mpi')]
    comparisons += [('centralised-optimised',v) for v in ('distributed-optimised-serial','decentralised-optimised-serial','distributed-optimised-mpi','decentralised-optimised-mpi','centralised-threads')]
    for b in backends:
        for baseline,candidate in comparisons:
            for n in counts:
                aa,bb=group(n,b,baseline),group(n,b,candidate)
                if not aa or not bb: continue
                cross.append(dict(backend=b,modules=n,baseline=baseline,candidate=candidate,
                                  speedup=float(np.median([r['step_ms'] for r in aa])/np.median([r['step_ms'] for r in bb])),
                                  all_candidate_repetitions_faster=max(r['step_ms'] for r in bb)<min(r['step_ms'] for r in aa),
                                  baseline_window_valid=all(r['exit_code']==0 for r in aa),candidate_window_valid=all(r['exit_code']==0 for r in bb)))
    with (folder/'crossovers.csv').open('w') as f:
        w=csv.DictWriter(f,list(cross[0]));w.writeheader();w.writerows(cross)
    (folder/'crossovers.json').write_text(json.dumps(cross,indent=2))
    fig,ax=plt.subplots(figsize=(8,4.6))
    for label,color in [('previous-vectorised','#596579'),('cached-serial','#21845f'),('cached-threads','#a250aa')]:
        ns=sorted(set(r['modules'] for r in kernels));values=[np.median([r['call_ms'] for r in kernels if r['modules']==n and r['variant']==label]) for n in ns]
        ax.plot(ns,values,'o-',label=label,color=color)
    ax.set(xscale='log',yscale='log',xlabel='Modules (kernel-only inputs)',ylabel='Downwash calculation (ms)',title='Cached arrays and NumPy worker threads')
    ax.grid();ax.legend(frameon=False);fig.tight_layout();save(fig,'downwash-kernels')
    fig,axs=plt.subplots(2,len(backends),figsize=(6.3*len(backends),7.3),squeeze=False)
    for col,b in enumerate(backends):
        for v in CENTRAL:
            for j,n in enumerate(counts):
                rr=group(n,b,v);x=j*4+CENTRAL.index(v)
                pp=np.median([r['physics_ms'] for r in rr]);cc=np.median([r['control_ms'] for r in rr])
                axs[0,col].bar(x,pp,color=COLORS[v],width=.85,label=LABELS[v] if j==0 else None)
                axs[0,col].bar(x,cc,bottom=pp,color=COLORS[v],alpha=.35,hatch='//',width=.85)
            vals=[np.median([r['tick_p99_ms'] for r in group(n,b,v)]) for n in counts]
            axs[1,col].plot(counts,vals,'o-',color=COLORS[v],label=LABELS[v])
        axs[0,col].set(title=BRAND[b]+' · solid physics / hatched control',ylabel='Compute / tick (ms)',yscale='log')
        axs[0,col].set_xticks(np.arange(len(counts))*4+1,[str(n) for n in counts]);axs[0,col].legend(frameon=False,fontsize=7)
        axs[1,col].set(xlabel='Modules',ylabel='Per-trial p99 tick time (ms)',xscale='log',yscale='log')
        axs[1,col].set_xticks(counts,[str(n) for n in counts]);axs[1,col].axhline(1000/meta['freq'],ls=':',color='#b5273b')
        for ax in axs[:,col]: ax.grid(axis='y');ax.set_axisbelow(True)
    fig.suptitle('Compute components and latency tails',fontsize=17,fontweight='bold');fig.tight_layout();save(fig,'components-latency')
    fig,axs=plt.subplots(2,len(backends),figsize=(6.3*len(backends),7.2),squeeze=False)
    for col,b in enumerate(backends):
        for v in CENTRAL:
            cpu=[np.median([r['parent_cpu_s']/r['simulated_s'] for r in group(n,b,v)]) for n in counts]
            rss=[np.median([r['parent_peak_rss_mib'] for r in memory if (r['modules'],r['backend'],r['variant'])==(n,b,v)]) for n in counts] if memory else [np.nan]*len(counts)
            axs[0,col].plot(counts,cpu,'o-',color=COLORS[v],label=LABELS[v])
            axs[1,col].plot(counts,rss,'o-',color=COLORS[v],label=LABELS[v])
        axs[0,col].set(title=BRAND[b],ylabel='Parent CPU s / simulated s',yscale='log')
        axs[1,col].set(xlabel='Modules',ylabel='Separate memory-probe peak (MiB)')
        for ax in axs[:,col]:
            ax.set_xscale('log');ax.set_xticks(counts,[str(n) for n in counts]);ax.grid();ax.legend(frameon=False,fontsize=7)
    fig.suptitle('Centralised resource cost · parent process and its threads',fontsize=17,fontweight='bold')
    fig.text(.05,.01,f'CPU: timing windows + observations. Memory: separate /proc VmHWM probes, setup + {meta["warmup_ticks"]} warm-up + 2 selected ticks. Parent only.',fontsize=9)
    fig.tight_layout(rect=(0,.04,1,.96));save(fig,'resources')
    if accuracy:
        fig,axs=plt.subplots(2,len(backends),figsize=(6.3*len(backends),7.5),squeeze=False)
        for col,b in enumerate(backends):
            for v in CENTRAL[1:]+['distributed-optimised-serial','decentralised-optimised-serial']:
                rr=sorted([r for r in accuracy if r['backend']==b and r['variant']==v],key=lambda r:r['modules'])
                for row,key in enumerate(('tracking_rmse_m','slot_max_m')):
                    y=[r[key]*100 for r in rr];axs[row,col].plot([r['modules'] for r in rr],y,'o-',color=COLORS[v],label=LABELS[v])
                    for r,yy in zip(rr,y):
                        if r['exit_code']: axs[row,col].plot(r['modules'],yy,'x',color='#b5273b',ms=12)
            axs[0,col].set_title(BRAND[b]);axs[0,col].set_ylabel(f'{meta["accuracy_s"]:g} s step-response RMSE (cm)')
            axs[0,col].set_yscale('log')
            axs[1,col].set(xlabel='Modules',ylabel='Maximum slot error (cm)',yscale='log')
            tolerance=meta.get('thresholds',{}).get('slot',.005)*100
            axs[1,col].axhline(tolerance,color='#b5273b',ls=':',label=f'{tolerance:g} cm rigidity threshold')
            for ax in axs[:,col]:
                ax.set_xscale('log');ax.set_xticks(counts,[str(n) for n in counts]);ax.grid();ax.legend(frameon=False,fontsize=7)
        fig.suptitle('Longer closed-loop accuracy and rigidity',fontsize=17,fontweight='bold')
        fig.text(.05,.01,'Red ×: any long-run check failed, including final position error; see the report for the failed checks.',fontsize=9)
        fig.tight_layout(rect=(0,.04,1,.96));save(fig,'accuracy-rigidity')
        fig,axs=plt.subplots(1,len(backends),figsize=(6.3*len(backends),4.4),squeeze=False)
        for col,b in enumerate(backends):
            for v in CENTRAL[1:]+['distributed-optimised-serial','decentralised-optimised-serial']:
                r=next((r for r in accuracy if r['backend']==b and r['variant']==v and r['modules']==max(counts)),None)
                if r is None: continue
                z=np.load(r['trace_path']);idx=list(range(0,len(z['compute_tick_ms']),max(1,r['freq']//48)))
                if idx[-1]!=len(z['compute_tick_ms'])-1: idx.append(len(z['compute_tick_ms'])-1)
                t=(np.array(idx[:len(z['position'])])+1)/r['freq']
                axs[0,col].plot(t,z['position'][:,0],color=COLORS[v],label=LABELS[v])
            axs[0,col].axhline(meta.get('step_m',.1),ls=':',color='#596579',label='Commanded position')
            axs[0,col].set(title=BRAND[b],xlabel='Time after step (s)',ylabel='Centre x (m)');axs[0,col].legend(frameon=False,fontsize=7);axs[0,col].grid()
        fig.suptitle(f'{max(counts)} modules · step response',fontsize=17,fontweight='bold');fig.tight_layout();save(fig,'large-step-response')
    if flights:
        fig,axs=plt.subplots(2,len(backends),figsize=(6.3*len(backends),6.5),squeeze=False)
        for col,b in enumerate(backends):
            for j,v in enumerate(CENTRAL):
                rr=[r for r in flights if r['backend']==b and r['variant']==v]
                for row,key,factor in ((0,'wall_s',1),(1,'tracking_rmse_m',100)):
                    values=[r[key]*factor for r in rr];axs[row,col].bar(j,np.median(values),color=COLORS[v],width=.65);axs[row,col].plot([j]*len(values),values,'o',color='#17253d',ms=3)
            axs[0,col].set_title(BRAND[b]);axs[0,col].set_ylabel('Whole-flight runtime (s)');axs[1,col].set_ylabel('Tracking RMSE (cm)')
            for ax in axs[:,col]: ax.set_xticks(range(3),['Regular','Optimised','Optimised\n+ 4 threads']);ax.grid(axis='y');ax.set_axisbelow(True)
        fig.suptitle(f'Complete {flights[0]["modules"]}-module mission · centralised paths',fontsize=17,fontweight='bold');fig.tight_layout();save(fig,'full-flight-centralised')
    if profiles: _profiles(folder,profiles)
    _text_report(folder,meta,rows,accuracy,flights,kernels,cross,profiles)


def _text_report(folder,meta,rows,accuracy,flights,kernels,cross,profiles):
    from modular_uav.benchmarks.scale_findings import findings
    lines=['# Extended controller scaling and centralised optimisation report\n\n',
           f"Measured source: `{meta['revision']}`; content hash `{meta['source_hash']}`. Machine: {meta['cpu']}.\n\n",
           'The earlier full-flight report is preserved in `../controller-benchmark/`. This extension separates post-dock scaling windows, longer step-response accuracy tests, and the original complete nine-module circle missions. All engine calls remain on the owner thread. No solver, contact, timestep or aerodynamic-law simplification was introduced.\n\n',
           findings(folder,meta,rows,accuracy,flights,kernels),
           '## Crossover evidence\n\n',
           'The table reports the first **tested count** where every measured candidate repetition was faster than every matched-baseline repetition. It is a repetition-range comparison, not a confidence interval or a proof of a universal threshold. Invalid windows are excluded only from this usable-timing designation; their timings remain in all raw files and curves. Long step-response validity is reported separately.\n\n',
           '| Backend | Baseline | Candidate | First timing win | First timing win with both windows valid |\n|---|---|---|---:|---:|\n']
    for b in meta['backends']:
        pairs=list(dict.fromkeys((r['baseline'],r['candidate']) for r in cross if r['backend']==b))
        for baseline,candidate in pairs:
            any_win=[r['modules'] for r in cross if r['backend']==b and r['baseline']==baseline and r['candidate']==candidate and r['all_candidate_repetitions_faster']]
            winning=[r['modules'] for r in cross if r['backend']==b and r['baseline']==baseline and r['candidate']==candidate and r['all_candidate_repetitions_faster'] and r['baseline_window_valid'] and r['candidate_window_valid']]
            lines.append(f"| {b} | {baseline} | {candidate} | {min(any_win) if any_win else 'Not observed'} | {min(winning) if winning else 'Not observed'} |\n")
    lines+=['\nCrossovers between **different physics implementations** quantify compute optimisation. Controller-architecture conclusions use the same regular or optimised physics on both sides. A first winning count is not assumed to remain a winner at every larger count; see [all comparisons](crossovers.csv).\n\n',
            '![Centralised scaling](centralised-scaling.png)\n\n![Controller crossover ratios](controller-crossovers.png)\n\n',
            '## Three centralised configurations: full-flight runtime and accuracy\n\n',
            '| Backend | Configuration | Median runtime s | RMSE cm | Passed |\n|---|---|---:|---:|---:|\n']
    for b in meta['backends']:
        for v in CENTRAL:
            rr=[r for r in flights if r['backend']==b and r['variant']==v]
            if rr: lines.append(f"| {b} | {LABELS[v]} | {np.median([r['wall_s'] for r in rr]):.2f} | {100*np.median([r['tracking_rmse_m'] for r in rr]):.4f} | {sum(r['exit_code']==0 for r in rr)}/{len(rr)} |\n")
    lines+=['\nRuntime includes model/executor setup and lazy imports, excludes eager driver imports and post-run plotting. Full-flight RMSE excludes approach and landing, as in the earlier report.\n\n![Full-flight centralised comparison](full-flight-centralised.png)\n\n',
            '## Scaling windows: measured numbers\n\n',
            f"Each timing trial uses {meta['warmup_ticks']} untimed hover ticks with equivalent fast physics and one untimed tick in the selected path, followed by {meta['ticks']} evolving closed-loop ticks ({meta['ticks']/meta['freq']:g} simulated s) after a 10 cm position step. MPI startup is in setup time. Every size/configuration/backend has {meta['repeats']} fresh-process repetitions. Compute excludes the extra 48 Hz accuracy observations; window wall time includes them. Setup and complete wall/CPU/RSS fields are retained in [results.csv](results.csv).\n\n",
            '| Modules | Backend | Variant | Tick ms | Physics ms | Control/supervision ms | Window RMSE cm | Passed |\n|---:|---|---|---:|---:|---:|---:|---:|\n']
    for n in meta['counts']:
        for b in meta['backends']:
            for v in VARIANTS:
                rr=[r for r in rows if r['modules']==n and r['backend']==b and r['variant']==v]
                if not rr: continue
                lines.append(f"| {n} | {b} | {v} | {np.median([r['step_ms'] for r in rr]):.3f} | {np.median([r['physics_ms'] for r in rr]):.3f} | {np.median([r['control_ms'] for r in rr]):.3f} | {100*np.median([r['tracking_rmse_m'] for r in rr]):.4f} | {sum(r['exit_code']==0 for r in rr)}/{len(rr)} |\n")
    lines+=['\n![Components and latency](components-latency.png)\n\n![Parent resources](resources.png)\n\n',
            'The raw timing `parent_peak_rss_mib` values retain an inherited launcher high-water floor on this Linux/Python build and must not be used as actual worker memory peaks. The memory panel instead uses [30 separate memory probes](memory.csv): fresh workers read their own `/proc/self/status` `VmHWM` after model setup, 24 equivalent-physics warm-up ticks, one selected-path warm-up tick and one selected-path step-response tick. These describe that short allocation protocol, not the peak of an entire long flight. No memory-probe times enter timing summaries. Parent CPU remains the process-time difference over the original timing windows and includes threads.\n\n',
            '## Longer accuracy and validity\n\n',
            'These are separate eight-second, already-docked step responses, one deterministic run per case. The regular path is directly measured in the short windows and full nine-module flights; it is not relabelled as a directly measured long regular run at large counts. Local long runs use serial execution. Thread/PID output equivalence is checked separately.\n\n',
            '\n']
    lines += ['\nLong-step operating envelope (all checks, including final error below 5 cm):\n\n',
              '| Backend | Variant | Module counts passing the 8 s test |\n|---|---|---|\n']
    for b in meta['backends']:
        for v in CENTRAL[1:]+['distributed-optimised-serial','decentralised-optimised-serial']:
            valid=[str(r['modules']) for r in accuracy if r['backend']==b and r['variant']==v and r['exit_code']==0]
            lines.append(f"| {b} | {v} | {', '.join(valid) if valid else 'None'} |\n")
    lines += ['\nDetailed long-step measurements:\n\n', '| Modules | Backend | Variant | RMSE cm | Final error cm | Max slot cm | Failed checks |\n|---:|---|---|---:|---:|---:|---|\n']
    for r in accuracy:
        failed=', '.join(k for k,v in r['checks'].items() if not v) or 'None'
        lines.append(f"| {r['modules']} | {r['backend']} | {r['variant']} | {100*r['tracking_rmse_m']:.4f} | {100*r['tracking_final_m']:.4f} | {100*r['slot_max_m']:.4f} | {failed} |\n")
    lines+=['\nA structure that violates the 0.5 cm slot tolerance is not a rigid assembly under the current settings. Tracking or timing wins there must not be read as successful rigid-body flight. These failures are retained and no solver stiffness was changed.\n\n![Accuracy and rigidity](accuracy-rigidity.png)\n\n![Largest step response](large-step-response.png)\n\n',
            '## Kernel-only threading crossover\n\n![Kernel scaling](downwash-kernels.png)\n\n',
            '| Modules | Previous vectorised ms | Cached serial ms | Cached threads ms | Thread/serial speed |\n|---:|---:|---:|---:|---:|\n']
    for n in sorted(set(r['modules'] for r in kernels)):
        a=[np.median([r['call_ms'] for r in kernels if r['modules']==n and r['variant']==v]) for v in ('previous-vectorised','cached-serial','cached-threads')]
        lines.append(f'| {n} | {a[0]:.4f} | {a[1]:.4f} | {a[2]:.4f} | {a[1]/a[2]:.3f}× |\n')
    lines+=['\nKernel inputs are identical tilted-grid snapshots with the same coefficients and rotor speeds. Source tables are immutable. Every output is checked against the previous vectorised formula. A kernel-only win does not imply a coupled-simulation win, where engine calls and state/control work also cost time.\n\n',
            '## Profiling and reproducibility\n\n[64-module profiling atlas](profiles/index.html), [largest-assembly atlas](profiles-largest/index.html), and [native/per-thread profiling atlas](profiles-native/index.html). The largest-assembly profiles use the timing horizon; the 64-module profiles use separate 96-tick, 64-module trials and never enter timing summaries. The main-thread flame charts show dispatch/waiting. The installed Python build records worker events in a main cProfile instance and produces inconsistent threaded cumulative totals. Threaded deterministic attempts are excluded. Instead, py-spy samples native and separate thread stacks at 250 Hz, including idle/wait stacks, in additional complete-worker recordings. Those recordings include startup and shutdown; sampled wall times across threads must not be added to obtain elapsed time. The valid single-threaded cProfile costs and owner-thread pyinstrument flame charts are retained. cProfile and pyinstrument attribute native engine work to Python bindings; py-spy resolves native frames where symbols are available. Profile durations differ from the 48-tick timing windows and must not be used as direct profiler-overhead estimates.\n\n',
            'Raw outputs: [timing CSV](results.csv), [accuracy CSV](accuracy.csv), [full-flight CSV](full-flights.csv), [kernel CSV](kernels.csv), [crossover evidence](crossovers.csv), manifest, per-trial logs and NPZ traces. CPU and peak RSS describe the parent process, including its threads, and exclude MPI workers. All force laws and 240 Hz integration are preserved; simulation wall-clock delays do not become delayed hardware feedback.\n\n',
            'Three repetitions provide descriptive variability, not a universal crossover claim. Results apply to these flat layouts, gains, hardware, ideal communication and L0 weld model. Full assembly/docking scalability and real-world fidelity are outside the prepared post-dock windows.\n']
    if profiles:
        lines.append('\n![PyBullet owner-thread hotspots](hotspots64-pybullet.png)\n\n![MuJoCo owner-thread hotspots](hotspots64-mujoco.png)\n')
    report=''.join(lines).replace('eight-second',f'{meta["accuracy_s"]:g}-second').replace('8 s test',f'{meta["accuracy_s"]:g} s test')
    report=re.sub(r'(!?)\[([^\]]*)\]\(([^)]+)\)',lambda m:m.group(0) if m[3].startswith('http') or (folder/m[3]).exists() else ('' if m[1] else m[2]+' (not collected)'),report)
    (folder/'REPORT.md').write_text(report)
    # Simple portable overview; report tables remain in the Markdown/CSV artifacts.
    imgs=['centralised-scaling','controller-crossovers','full-flight-centralised','components-latency','accuracy-rigidity','large-step-response','downwash-kernels','resources','hotspots64-pybullet','hotspots64-mujoco']
    page='<!doctype html><meta charset="utf-8"><title>UAV scalability study</title><style>body{font:16px system-ui;max-width:1250px;margin:40px auto;padding:0 24px;color:#20314a;background:#fafbfd}img{width:100%;margin:24px 0}p{line-height:1.6}a{color:#176ba0}</style><h1>UAV scalability and centralised compute</h1><p><a href="REPORT.md">Complete report and tables</a> · <a href="profiles/index.html">64-module flame charts</a> · <a href="profiles-largest/index.html">Largest-assembly flame charts</a> · <a href="profiles-native/index.html">Native/per-thread flame graphs</a> · <a href="results.csv">Timing data</a> · <a href="crossovers.csv">Crossover evidence</a></p><p>9–256 modules, two simulators, matched physics settings, explicit validity checks. Red crosses mark failed short-window checks. Short-window timing, longer accuracy and full flights are separate experiments.</p>'
    page+=''.join(f'<img src="{n}.png">' for n in imgs if (folder/(n+'.png')).exists())
    page=re.sub(r'<a href="([^"]+)">([^<]*)</a>',lambda m:m.group(0) if (folder/m[1]).exists() else html.escape(m[2])+' (not collected)',page)
    (folder/'index.html').write_text(page)


def _profiles(folder,rows):
    from modular_uav.benchmarks.profiling import call_tables
    items=[];hotspots=[]
    for b in sorted(set(r['backend'] for r in rows)):
        for v in CENTRAL:
            pair=[r for r in rows if r['backend']==b and r['variant']==v]
            links=[]
            for r in pair:
                p=Path(r['profile_path'])
                if r['profiler']=='cprofile':
                    costs=call_tables([p.with_suffix('.pstats')],p);hotspots.append((b,v,costs))
                    links += [('cProfile costs',p.with_suffix('.txt').name),('Call costs CSV',p.with_suffix('.calls.csv').name),('Caller/callee CSV',p.with_suffix('.edges.csv').name)]
                    work=p.parent/(p.name+'-math-workers')
                    pp=[x for x in work.glob('*.pstats') if x.stat().st_mtime_ns>=Path(r['result_path']).stat().st_mtime_ns] if work.exists() else []
                    if pp:
                        dest=p.parent/(p.name+'-thread-math');call_tables(pp,dest);links.append((f'Thread math costs ({len(pp)} threads)',dest.with_suffix('.txt').name))
                else: links += [('Interactive flame chart',p.with_suffix('.html').name),('Speedscope recording',p.with_suffix('.speedscope.json').name)]
            items.append(f'<article><h2>{BRAND[b]} · {html.escape(LABELS[v])}</h2><ul>'+''.join(f'<li><a href="{html.escape(url)}">{html.escape(label)}</a></li>' for label,url in links)+'</ul></article>')
    page='<!doctype html><meta charset="utf-8"><title>Scalability profiling atlas</title><style>body{font:16px system-ui;max-width:1100px;margin:40px auto;padding:20px;color:#20314a;background:#f6f8fc}main{display:grid;grid-template-columns:1fr 1fr;gap:20px}article{padding:20px;background:white;border-radius:12px;border:1px solid #dce4ef}h2{font-size:19px}li{margin:12px 0}a{color:#176ba0}p{line-height:1.6}</style><h1>64-module profiling atlas</h1><p>Separate cProfile and 1 ms sampled recordings. Single-threaded cProfile tables are valid; threaded deterministic attempts are excluded because this Python build records cross-thread events and inconsistent cumulative totals. See the separate <a href="../profiles-native/index.html">native/per-thread atlas</a> for threaded stack evidence. Native internals are attributed to their Python bindings. Main-thread waiting is not worker CPU time; inclusive times across threads must not be added to elapsed wall time.</p><p><a href="../index.html">Study overview</a> · <a href="../REPORT.md">Full report</a></p><main>'+''.join(items)+'</main>'
    (folder/'profiles/index.html').write_text(page)

    for b in sorted(set(r['backend'] for r in rows)):
        fig,axs=plt.subplots(2,1,figsize=(12,8))
        for j,v in enumerate(CENTRAL[:2]):
            costs=next(c for bb,vv,c in hotspots if bb==b and vv==v)
            top=sorted(costs,key=lambda c:c['self_s'],reverse=True)[:10][::-1]
            axs[j].barh(range(len(top)),[c['self_s'] for c in top],color=COLORS[v])
            axs[j].set_yticks(range(len(top)),[Path(c['file']).name+':'+c['function'] for c in top],fontsize=7)
            axs[j].set(title=LABELS[v],xlabel='Owner-thread exclusive time (s)');axs[j].grid(axis='x')
        fig.suptitle(BRAND[b]+' · 64-module deterministic profile',fontsize=17,fontweight='bold')
        fig.tight_layout()
        for ext in ('png','svg'): fig.savefig(folder/f'hotspots64-{b}.{ext}',dpi=175,bbox_inches='tight')
        plt.close(fig)
