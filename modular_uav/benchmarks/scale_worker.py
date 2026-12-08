"""Internal worker for real, preassembled post-dock closed-loop scaling trials."""
import json
import math
import os
import resource
import sys
import time
from pathlib import Path
import numpy as np


def run(spec):
    sys.path.insert(0, spec['checkout'])
    from modular_uav import sims
    from modular_uav.config import load
    from modular_uav.config.fields import BY_NAME
    from modular_uav.benchmarks.protocol import arguments
    from modular_uav.control.execution import ControllerExecutor
    from modular_uav.dock.mission import Mission
    from scipy.spatial.transform import Rotation
    args = arguments(spec.get('config_overrides',{}),BY_NAME)+['--cage','box','--layout','square','--fill','solid','--fractal','1',
            '--sim',spec['backend'],'--size',str(math.isqrt(spec['modules'])),
            '--controller',spec['controller'],'--controller_executor',spec['executor'],
            '--physics_implementation',spec['physics_implementation'],'--physics_workers',str(spec.get('physics_workers',spec['workers'])),
            '--controller_workers',str(spec.get('controller_workers',spec['workers'])),'--meet_z',str(spec['height']),
            '--print_every','0','--hover_t','1000000','--freq',str(spec['freq'])]
    cfg = load(args)
    setup = time.perf_counter()
    m = Mission(cfg)
    sim = sims.make(cfg, m.p + [0,0,cfg.meet_z], m.welds, yaws=m.yaws,
                    mtypes=m.mtypes, kinds=m.kinds, no_contact=m.no_contact)
    sim.controller_executor = ControllerExecutor(cfg.controller_executor, cfg.controller_workers)
    profiler = None
    try:
        m.attach(sim,0,0)
        sim.snap()
        m.phase,m.t_phase = 'HOVER',0.
        # Warm each actual controller/executor, using the equivalent fast force path.
        # All cases use identical warm-up duration. The selected regular path also gets
        # one untimed native tick before the measured reference step.
        profile_folder=os.environ.pop('MODULAR_UAV_DW_PROFILES',None)
        selected = cfg.physics_implementation
        cfg.physics_implementation = 'optimised'
        for k in range(spec['warmup_ticks']):
            rpm,_ = m.step(k);sim.step(rpm)
        cfg.physics_implementation = selected
        rpm,_ = m.step(spec['warmup_ticks']);sim.step(rpm)
        setup = time.perf_counter() - setup
        m.p_d = m.p_d + [spec['step_m'],0,0]
        if profile_folder: os.environ['MODULAR_UAV_DW_PROFILES']=profile_folder
        mode = spec.get('profiler')
        if mode == 'cprofile':
            import cProfile
            profiler=cProfile.Profile();profiler.enable()
        elif mode == 'sampling':
            from pyinstrument import Profiler
            profiler=Profiler(interval=spec.get('sample_ms',1.0)/1000);profiler.start()
        control,physics,errors,slots,tilts,positions,targets = [],[],[],[],[],[],[]
        minimum_z=float('inf')
        cpu=time.process_time();start=time.perf_counter()
        for k in range(spec['ticks']):
            tick=time.perf_counter()
            rpm,_ = m.step(k+spec['warmup_ticks']+1)
            after=time.perf_counter()
            sim.step(rpm)
            end=time.perf_counter()
            control.append(after-tick);physics.append(end-after)
            # Observation/accuracy analysis is timed separately from compute ticks.
            if k % max(1, cfg.freq // cfg.log_rate) and k != spec["ticks"] - 1:
                continue
            states=[sim.state(i) for i in m.ids]
            P,pos,_=m.com(states);R=states[0][2]
            errors.append(float(np.linalg.norm(pos-m.p_d)))
            slots.append(float(np.linalg.norm((P-P[0])@R-(m.p-m.p[0]),axis=1).max()))
            tilts.append(float(np.degrees(np.arccos(np.clip(R[2,2],-1,1)))))
            minimum_z=min(minimum_z,float(P[:,2].min()))
            positions.append(pos);targets.append(m.p_d.copy())
            if not np.isfinite(P).all():
                break
        wall=time.perf_counter()-start;cpu=time.process_time()-cpu
        if mode == 'cprofile':
            profiler.disable();profiler.dump_stats(spec['profile_path']+'.pstats')
        elif mode == 'sampling':
            profiler.stop()
            from pyinstrument.renderers import HTMLRenderer,SpeedscopeRenderer
            Path(spec['profile_path']+'.html').write_text(profiler.output(HTMLRenderer(timeline=True,show_all=True)))
            Path(spec['profile_path']+'.speedscope.json').write_text(profiler.output(SpeedscopeRenderer()))
        ms=1000*(np.array(control)+np.array(physics))
        completed=len(ms)==spec['ticks'] and np.isfinite(positions).all()
        thresholds=spec.get('thresholds',dict(min_z=.1,slot=.005,tracking=.1,final=.05))
        checks=dict(completed=bool(completed),clear_of_ground=minimum_z>thresholds['min_z'],
                    rigid=max(slots,default=float('inf'))<thresholds['slot'],
                    tracking=float(np.sqrt(np.mean(np.square(errors))))<thresholds['tracking'],
                    settled=errors[-1]<thresholds['final'] if spec['kind']=='accuracy' else True)
        result=dict(**spec,setup_s=setup,window_wall_s=wall,compute_s=sum(control)+sum(physics),
                    control_s=sum(control),physics_s=sum(physics),parent_cpu_s=cpu,
                    parent_peak_rss_mib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,
                    step_ms=float(ms.mean()),control_ms=1000*float(np.mean(control)),physics_ms=1000*float(np.mean(physics)),
                    simulated_s=len(ms)/cfg.freq,rtf=(len(ms)/cfg.freq)/wall,
                    tracking_rmse_m=float(np.sqrt(np.mean(np.square(errors)))),tracking_max_m=max(errors),
                    tracking_final_m=errors[-1],slot_max_m=max(slots),tilt_max_deg=max(tilts),minimum_module_z_m=minimum_z,
                    tick_p50_ms=float(np.percentile(ms,50)),tick_p95_ms=float(np.percentile(ms,95)),
                    tick_p99_ms=float(np.percentile(ms,99)),tick_max_ms=float(ms.max()),
                    deadline_miss_fraction=float(np.mean(ms>1000/cfg.freq)),checks=checks,exit_code=int(not all(checks.values())))
        np.savez_compressed(spec['trace_path'],compute_tick_ms=ms,physics_tick_ms=np.array(physics)*1000,
                            mission_tick_ms=np.array(control)*1000,position=np.array(positions),target=np.array(targets),
                            error=np.array(errors),slot_error=np.array(slots),tilt=np.array(tilts))
        Path(spec['result_path']).write_text(json.dumps(result,indent=2))
    finally:
        sim.controller_executor.close();sim.close()


if __name__=='__main__':
    run(json.loads(sys.argv[1]))
