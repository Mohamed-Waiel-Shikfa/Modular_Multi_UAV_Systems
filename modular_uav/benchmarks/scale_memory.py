"""Independent short memory probes, avoiding inherited getrusage RSS floors."""
import resource
import runpy
from pathlib import Path


def run(worker):
    original=resource.getrusage
    def usage(who):
        value=original(who)
        if who==resource.RUSAGE_SELF:
            fields=list(value)
            fields[2]=int(next(line.split()[1] for line in Path('/proc/self/status').read_text().splitlines()
                               if line.startswith('VmHWM:')))
            return resource.struct_rusage(fields)
        return value
    resource.getrusage=usage
    runpy.run_path(worker,run_name='__main__')


def collect(folder,timing):
    from modular_uav.benchmarks.scalability import CENTRAL,launch,write_results
    from modular_uav.benchmarks.protocol import inherited_spec
    folder=Path(folder);root=Path(timing[0]['checkout']);records=[]
    for n in sorted({r['modules'] for r in timing}):
        for backend in sorted({r['backend'] for r in timing}):
            for variant in CENTRAL:
                r=next(r for r in timing if (r['modules'],r['backend'],r['variant'])==(n,backend,variant))
                spec=inherited_spec(r)
                spec.update(ticks=1,kind='memory',repeat=0,rss_measurement='proc-vmhwm')
                records.append(launch(root,folder/'memory',spec,True));write_results(folder,records,'memory')
