"""Module-count sweep and centralised optimisation study, through simulate.py."""
import csv
import hashlib
import json
import os
import platform
import random
import shutil
import subprocess
import sys
from pathlib import Path
from importlib.metadata import version
import numpy as np

from modular_uav.benchmarks.variants import SCALABILITY as VARIANTS
CENTRAL = list(VARIANTS)[:3]


def source_hash(root):
    files=sorted(p for p in (root/'modular_uav').rglob('*.py') if
                 not {'benchmarks','reports'}.intersection(p.parts) or
                 p.name in ('scale_worker.py','worker.py','protocol.py','variants.py'))
    h=hashlib.sha256()
    for p in files:
        h.update(str(p.relative_to(root)).encode());h.update(p.read_bytes())
    return h.hexdigest()


def launch(root, folder, spec, resume=True):
    folder.mkdir(exist_ok=True,parents=True)
    stem=f"{spec['kind']}-{spec['backend']}-{spec['modules']}-{spec['variant']}-{spec['repeat']}"
    p=folder/stem
    spec={**spec,'checkout':str(root),'result_path':str(p.with_suffix('.json')),'trace_path':str(p.with_suffix('.npz'))}
    if resume and p.with_suffix('.json').exists():
        old=json.loads(p.with_suffix('.json').read_text())
        if all(old.get(k)==v for k,v in spec.items()) and p.with_suffix('.npz').exists():
            return old
    print(stem,flush=True)
    env={**os.environ,'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}
    if spec.get('profiler')=='cprofile':
        if spec['executor']=='mpi':
            d=folder/(stem+'-workers');d.mkdir(exist_ok=True);env['MODULAR_UAV_WORKER_PROFILES']=str(d)
    worker='worker.py' if spec['kind']=='full-flight' else 'scale_worker.py'
    if spec.get('profiler'):
        spec['profile_path']=str(p)
    # The original full-flight worker derives this field from the mission.
    payload={k:v for k,v in spec.items() if k!='modules' or worker!='worker.py'}
    path=repr(str(root/'modular_uav/benchmarks'/worker))
    bootstrap="import runpy;runpy.run_path("+path+",run_name='__main__')"
    if spec.get('rss_measurement')=='proc-vmhwm':
        bootstrap='from modular_uav.benchmarks.scale_memory import run;run('+path+')'
    command=[sys.executable,'-c',bootstrap,json.dumps(payload)]
    if spec.get('profiler')=='native':
        binary=shutil.which('py-spy') or str(Path(sys.executable).with_name('py-spy'))
        suffix='.native.svg' if spec['native_format']=='flamegraph' else '.speedscope.json'
        command=[binary,'record','--native','--threads','--idle','--rate',str(spec.get('native_rate',250)),'--format',spec['native_format'],
                 '--output',str(p)+suffix,'--']+command
    with p.with_suffix('.log').open('w') as log:
        subprocess.run(command,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=1800)
    return json.loads(p.with_suffix('.json').read_text())


def write_results(output, rows, name):
    (output/(name+'.json')).write_text(json.dumps(rows,indent=2))
    if rows:
        keys=[k for k,v in rows[0].items() if not isinstance(v,(dict,list))]
        with (output/(name+'.csv')).open('w') as f:
            w=csv.DictWriter(f,keys,extrasaction='ignore');w.writeheader();w.writerows(rows)
    else:
        (output/(name+'.csv')).write_text('')


def kernel_study(root, output, repeats, workers, counts=(9,25,64,144,256,512,1024,2048), cfg=None):
    import importlib.util,time
    from types import SimpleNamespace
    from modular_uav.config import load
    from modular_uav.physics.batched import DownwashKernel
    old=output/'previous_batched.py'
    old.write_text(subprocess.check_output(['git','show','54baead:modular_uav/physics/batched.py'],cwd=root,text=True))
    module=importlib.util.spec_from_file_location('previous_batched',old);ref=importlib.util.module_from_spec(module);module.loader.exec_module(ref)
    cfg=cfg or load([])
    env=SimpleNamespace(DW_COEFF_1=2267.18,DW_COEFF_2=.16,DW_COEFF_3=-.11,PROP_RADIUS=.023135,L=.0397,KF=3.16e-10)
    rows=[]
    for n in counts:
        side=int(np.ceil(np.sqrt(n)));i=np.arange(n);xy=np.column_stack((i%side,i//side))*.12
        pos=np.column_stack((xy,2+.03*xy[:,0]+.01*xy[:,1]))
        rpm=np.full((n,4),15000.);coefs=[vars(env).copy() for _ in range(n)];scales=np.ones(n)
        expected=ref.downwash_forces(pos,rpm,coefs,scales,cfg,env)
        kernels=[('previous-vectorised',lambda:ref.downwash_forces(pos,rpm,coefs,scales,cfg,env),None)]
        for label,threads in (('cached-serial',1),('cached-threads',workers)):
            kernel=DownwashKernel(coefs,scales,cfg,env,threads)
            kernels.append((label,lambda k=kernel:k(pos,rpm),kernel))
        for label,fn,kernel in kernels:
            try:
                start=time.perf_counter();value=fn();warm=time.perf_counter()-start
                error=float(np.max(np.abs(value-expected)));assert np.allclose(value,expected,rtol=2e-13,atol=1e-12)
                calls=max(2,min(1000,int(.1/max(warm,1e-6))))
                for rep in range(repeats):
                    start=time.perf_counter()
                    for _ in range(calls): fn()
                    rows.append(dict(modules=n,variant=label,repeat=rep,calls=calls,
                                     call_ms=1000*(time.perf_counter()-start)/calls,max_force_difference_n=error))
            finally:
                if kernel: kernel.close()
    write_results(output,rows,'kernels')
    return rows


def run(cfg):
    from modular_uav.benchmarks.protocol import overrides
    from modular_uav.config.loader import dump
    root=Path(__file__).resolve().parents[2];output=Path(cfg.output_folder).resolve();output.mkdir(exist_ok=True,parents=True)
    fingerprint=source_hash(root)
    manifest=dict(source_hash=fingerprint,revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True,cwd=root).strip(),
                  counts=cfg.scale_counts,backends=cfg.benchmark_backends,repeats=cfg.benchmark_repeats,ticks=cfg.scale_ticks,
                  warmup_ticks=cfg.scale_warmup_ticks,freq=cfg.freq,accuracy_s=cfg.scale_accuracy_s,
                  workers=cfg.physics_workers,physics_workers=cfg.physics_workers,controller_workers=cfg.controller_workers,
                  python=sys.version,platform=platform.platform(),
                  versions={p:version(p) for p in ('numpy','scipy','mujoco','pybullet','mpi4py','pyinstrument')},
                  variants={v:VARIANTS[v] for v in cfg.scale_variants},seed=cfg.benchmark_seed,
                  profile_count=cfg.scale_profile_count,profile_ticks=cfg.scale_profile_ticks,
                  native_rate=cfg.scale_native_rate,sample_ms=cfg.profile_sample_ms,
                  thresholds=dict(slot=cfg.scale_slot_tol_m,tracking=cfg.scale_tracking_tol_m,final=cfg.scale_final_tol_m,min_z=cfg.scale_min_z_m),
                  height=cfg.scale_height,step_m=cfg.scale_step_m,kernel_counts=cfg.scale_kernel_counts,
                  accuracy_variants=cfg.scale_accuracy_variants,full_flight_scenario=cfg.scale_full_flight_scenario,
                  previous_report=str(root/'results/controller-benchmark/REPORT.md'))
    manifest['cpu']=next(l.split(':',1)[1].strip() for l in Path('/proc/cpuinfo').read_text().splitlines() if l.startswith('model name'))
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2))
    (output/'resolved-config.yaml').write_text(dump(cfg))
    print('Downwash kernel sweep',flush=True)
    kernel_study(root,output,cfg.benchmark_repeats,cfg.physics_workers,cfg.scale_kernel_counts,cfg)
    base=dict(source_hash=fingerprint,workers=cfg.physics_workers,physics_workers=cfg.physics_workers,
              controller_workers=cfg.controller_workers,height=cfg.scale_height,freq=cfg.freq,
              warmup_ticks=cfg.scale_warmup_ticks,step_m=cfg.scale_step_m,config_overrides=overrides(cfg),
              sample_ms=cfg.profile_sample_ms,profile_count=cfg.scale_profile_count,profile_ticks=cfg.scale_profile_ticks,
              native_rate=cfg.scale_native_rate,thresholds=dict(slot=cfg.scale_slot_tol_m,tracking=cfg.scale_tracking_tol_m,
              final=cfg.scale_final_tol_m,min_z=cfg.scale_min_z_m))
    timing=[];rng=random.Random(cfg.benchmark_seed)
    # Interleave variants within each size; sizes rise so pilots expose resource limits early.
    for n in cfg.scale_counts:
        for rep in range(cfg.benchmark_repeats):
            work=[(b,v) for b in cfg.benchmark_backends for v in cfg.scale_variants];rng.shuffle(work)
            for backend,name in work:
                ctrl,physics,executor=VARIANTS[name]
                spec=dict(**base,modules=n,backend=backend,variant=name,controller=ctrl,
                          physics_implementation=physics,executor=executor,repeat=rep,ticks=cfg.scale_ticks,kind='timing')
                timing.append(launch(root,output/'trials',spec,cfg.scale_resume));write_results(output,timing,'results')
    accuracy=[]
    for n in cfg.scale_counts:
        for backend in cfg.benchmark_backends:
            for name in cfg.scale_accuracy_variants:
                ctrl,physics,executor=VARIANTS[name]
                spec=dict(**base,modules=n,backend=backend,variant=name,controller=ctrl,
                          physics_implementation=physics,executor=executor,repeat=0,ticks=int(cfg.scale_accuracy_s*cfg.freq),kind='accuracy')
                accuracy.append(launch(root,output/'accuracy',spec,cfg.scale_resume));write_results(output,accuracy,'accuracy')
    write_results(output,accuracy,'accuracy')
    flights=[]
    if cfg.scale_full_flights:
        from modular_uav.config import load
        from modular_uav.dock.mission import Mission
        flight_modules=Mission(load(['--scenario',cfg.scale_full_flight_scenario])).N
        for rep in range(cfg.benchmark_repeats):
            for backend in cfg.benchmark_backends:
                for name in CENTRAL:
                    ctrl,physics,executor=VARIANTS[name]
                    spec=dict(**base,modules=flight_modules,backend=backend,variant=name,controller=ctrl,physics_implementation=physics,
                              executor=executor,repeat=rep,kind='full-flight',scenario=str((root/cfg.scale_full_flight_scenario).resolve()),case=Path(cfg.scale_full_flight_scenario).stem)
                    flights.append(launch(root,output/'full-flights',spec,cfg.scale_resume));write_results(output,flights,'full-flights')
    write_results(output,flights,'full-flights')
    from modular_uav.benchmarks.scale_memory import collect as memory_probes
    if cfg.scale_memory_probes: memory_probes(output,timing)
    else: write_results(output,[],'memory')
    profiles=[]
    if cfg.scale_profiles:
        for backend in cfg.benchmark_backends:
            for name in CENTRAL:
                ctrl,physics,executor=VARIANTS[name]
                for mode in (('sampling',) if name=='centralised-threads' else ('cprofile','sampling')):
                    spec=dict(**base,modules=cfg.scale_profile_count,backend=backend,variant=name,controller=ctrl,physics_implementation=physics,
                              executor=executor,repeat=mode,ticks=max(cfg.scale_ticks,cfg.scale_profile_ticks),kind='profile',profiler=mode)
                    profiles.append(launch(root,output/'profiles',spec,cfg.scale_resume))
        write_results(output,profiles,'profiles')
        from modular_uav.benchmarks.scale_native_profiles import collect
        if cfg.scale_native_profiles: collect(output,timing)
        if max(cfg.scale_counts)>cfg.scale_profile_count:
            from modular_uav.benchmarks.scale_extra_profiles import collect as extra_profiles
            extra_profiles(output,timing)
    write_results(output,profiles,'profiles')
    from modular_uav.benchmarks.scale_report import render
    render(output)
    print('Scalability study complete:',output,flush=True)
    return int(any(r['exit_code'] for r in timing+accuracy+flights))
