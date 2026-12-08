"""Build the consolidated report via simulate.py --task report, without simulations."""
import html
import csv
import json
import shutil
import statistics
import subprocess
import zipfile
from datetime import datetime,timezone
from pathlib import Path
from .audit import configuration_audit
from .catalog import FIGURES,ATLASES
from .methods import METHODS
from .storage import archive,consolidate
from modular_uav.benchmarks.variants import SCALABILITY

esc=lambda value:html.escape(str(value))


def table(headers,rows):
    return '<div class="table-wrap"><table><thead><tr>'+''.join('<th>'+esc(x)+'</th>' for x in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+esc(x)+'</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table></div>'


def variant_rows():
    return [(name,controller,executor,physics) for name,(controller,physics,executor) in SCALABILITY.items()]


def source_snapshots(root,output):
    paths={p for m in METHODS.values() for p in m['scripts']}
    paths.update(['simulate.py','modular_uav/config/fields.py','modular_uav/config/loader.py',
                  'modular_uav/benchmarks/variants.py','modular_uav/benchmarks/protocol.py',
                  'modular_uav/tasks/__init__.py','tests/test_report_and_protocol.py','tests/test_controller_variants.py',
                  'tests/test_config.py','requirements.txt',
                  'scenarios/studies/benchmark.yaml','scenarios/studies/scalability.yaml','scenarios/studies/report.yaml'])
    for name in paths:
        src=root/name
        if src.is_file():
            dest=output/'implementation'/name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,dest)
    for src in (root/'modular_uav/reports').iterdir():
        if src.is_file():
            dest=output/'implementation/modular_uav/reports'/src.name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,dest)
    # Extract historical source without editing the preserved studies or their hashes.
    saved=output/'studies/scalability-centralised/reproduction/project-source.zip'
    if saved.is_file():
        with zipfile.ZipFile(saved) as z:
            for name in paths:
                if name in z.namelist():
                    dest=output/'protocol-snapshots/scalability-centralised'/name;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(z.read(name))
    old=output/'studies/controller-benchmark/manifest.json'
    if old.is_file():
        revision=json.loads(old.read_text())['revision']
        for name in paths:
            result=subprocess.run(['git','show',revision+':'+name],cwd=root,capture_output=True)
            if result.returncode==0:
                dest=output/'protocol-snapshots/controller-benchmark'/name;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(result.stdout)


def script_links(output,method):
    links=[]
    for name in method['scripts']:
        historical=Path('protocol-snapshots')/method['study']/name
        path=historical if (output/historical).is_file() else Path('implementation')/name
        label='historical snapshot' if path==historical else 'current implementation'
        links.append(f'<a href="{esc(path.as_posix())}"><code>{esc(name)}</code></a> <small>({label})</small>')
    return '<br>'.join(links)


def method_html(output,key):
    m=METHODS[key]
    return (f'<article class="method" id="method-{key}"><h3>{esc(m["title"])}</h3><p>{esc(m["question"])}</p>'
            f'<p class="links">Testing scripts:<br>{script_links(output,m)}</p><pre><code>{esc(m["command"])}</code></pre>'
            '<div class="columns"><div><h4>Swept in the recorded study</h4>'+table(['Parameter','Values'],m['swept'].items())+
            '</div><div><h4>Held fixed in the recorded study</h4>'+table(['Parameter','Value'],m['fixed'].items())+
            f'</div></div><p class="note">{esc(m["caveat"])}</p></article>')


def configuration_html(audit):
    rows=[]
    for name,info in audit['selectors'].items():
        values=', '.join(info['choices']) if info['choices'] else str(info['default'])
        rows.append((name,'--'+name,values,info['help']))
    return ('<p>Each selector is registered once in <a href="implementation/modular_uav/config/fields.py">fields.py</a> and accepted by the same YAML/CLI loader. CLI overrides YAML; YAML overrides defaults. Branches preserve experiments; selecting an algorithm does not require a branch switch.</p>'+
            table(['YAML key','CLI flag','Choices / default','Computation controlled'],rows)+
            '<h3>Named combinations in the scaling study</h3>'+
            table(['Variant','controller','controller_executor','physics_implementation'],variant_rows())+
            '<p class="note">'+esc(audit['execution_scope'])+'</p>'+
            '<pre><code># One normal mission; change any selector from YAML or CLI\ntask: dock\ncontroller: distributed\ncontroller_executor: mpi\ncontroller_workers: 4\nphysics_implementation: optimised_threads\nphysics_workers: 4</code></pre>'+
            '<pre><code>python simulate.py --scenario scenarios/box/3x3.yaml --circle true \\\n  --controller decentralised --controller_executor threads \\\n  --physics_implementation optimised --physics_workers 4</code></pre>'+
            '<p>The example shows independent selectors; it is not a claim that every Cartesian combination was benchmarked. The tables below identify the combinations actually measured. '+
            f'The configuration audit checked YAML/CLI equivalence for all <strong>{audit["yaml_cli_combinations_checked"]}</strong> selector combinations; this is a parser check, not a flight test. <a href="configuration-audit.json">Audit details</a>.</p>'+
            '<p>Benchmark tasks deliberately sweep their named matrices. Use <code>benchmark_variants</code>, <code>benchmark_executors</code>, <code>benchmark_micro_counts</code>, <code>benchmark_selection_count</code>, <code>benchmark_seed</code>, <code>scale_variants</code>, <code>scale_accuracy_variants</code>, <code>scale_counts</code> and <code>scale_kernel_counts</code> to select a sweep. Timing, accuracy, profile horizons, thresholds and worker counts are fields too; see the <a href="implementation/scenarios/studies/scalability.yaml">current experiment YAML</a> and <a href="implementation/modular_uav/config/fields.py">registry</a>.</p>'+
            '<p><strong>Historical versus current:</strong> the core algorithm/executor/physics selectors already existed when these measurements were made. Additional benchmark protocol settings were exposed in fields during this organisation pass. Existing timings were not rerun or relabelled. Recorded parameters below come from the original manifests/drivers; current examples describe future runs.</p>')


def build(output,inventory,audit):
    root=Path(__file__).resolve().parents[2];source_snapshots(root,output)
    def data(study,name):
        p=output/'studies'/study/(name+'.json');return json.loads(p.read_text()) if p.is_file() else []
    old=data('controller-benchmark','results');scale=data('scalability-centralised','results')
    flights=data('scalability-centralised','full-flights');accuracy=data('scalability-centralised','accuracy')
    content=['<header id="start"><span class="eyebrow">Recorded experiments · 21–22 November 2026</span><h1>Control & simulation performance</h1><p class="lead">One place for the controller comparison, larger-module scaling, centralised optimisation and profiling. Every figure includes its test, reading direction and takeaway.</p><div class="actions"><a href="REPORT.md">Complete Markdown report</a><a href="../'+esc(output.name)+'.zip">Download everything</a><a href="#configuration">YAML / CLI selectors</a></div></header>',
        '<div class="cards"><article class="card"><div class="number">4–256 modules</div><p>Coupled simulations on PyBullet and MuJoCo; downwash snapshots extend to 2048.</p></article><article class="card"><div class="number">Separate evidence</div><p>Complete missions, short timing windows, longer accuracy tests and instrumented profiles answer different questions.</p></article></div>',
        '<section><h2>What the evidence says</h2><ul><li><strong>Cached centralised physics is the clearest speed gain.</strong> The new nine-module missions take about half the regular runtime, with unchanged reported RMSE.</li><li><strong>No matched-physics controller compute crossover through 256.</strong> Kernel threading first wins at the tested 256 inputs; a coupled-simulator threading crossover is not established by the repetition ranges.</li><li><strong>Large-assembly flight validity changes the choice.</strong> PyBullet local controllers pass the eight-second tests at 144 and 256 where centralised fails. MuJoCo has stricter observed limits; no tested controller passes every long-run check at 144/256.</li></ul>']
    rows=[]
    for b in ('pybullet','mujoco'):
        for v in ('centralised-regular','centralised-optimised','centralised-threads'):
            rr=[r for r in flights if r['backend']==b and r['variant']==v]
            if rr:rows.append((b,v,f'{statistics.median(r["wall_s"] for r in rr):.2f}',f'{100*statistics.median(r["tracking_rmse_m"] for r in rr):.4f}',f'{sum(r["exit_code"]==0 for r in rr)}/{len(rr)}'))
    content+=[table(['Simulator','Centralised configuration','Full-flight median s ↓','RMSE cm ↓','Passed ↑'],rows),
        '<p class="muted">These are the extension’s complete nine-module flights, not the 0.2 s scaling windows. Failed large cases remain in every timing table and plot. Tracking error against a simulated target is not real-world model validation.</p></section>',
        '<section id="configuration"><h2>Declarative configuration audit</h2>'+configuration_html(audit)+'</section>',
        '<section id="methods"><h2>What was tested, and how</h2><p>Expand a protocol for its actual test scripts and parameters. “Swept” means varied between cases; “fixed” means held constant within that experiment. Repetitions estimate descriptive variability, not independent hardware populations.</p>']
    md=['# Control and simulation performance\n\n[Open the annotated HTML report](index.html). Both studies and all raw evidence are inside this folder.\n\n',
        '## Conclusions\n\nCached centralised physics roughly halves nine-module full-flight runtime. No matched-physics controller compute crossover was observed through 256 modules. Local control has a larger passing envelope in the large PyBullet step tests. Small median threading gains at 256 overlap repetition ranges.\n\n',
        '## Declarative selectors\n\n']
    headers=['Simulator','Centralised configuration','Full-flight median s (lower better)','RMSE cm (lower better)','Passed']
    md.insert(2,'## Complete nine-module mission comparison\n\n| '+' | '.join(headers)+' |\n|'+ '|'.join(['---']*len(headers))+'|\n'+''.join('| '+' | '.join(map(str,row))+' |\n' for row in rows)+'\n')
    for name,info in audit['selectors'].items():md.append(f'- `{name}` / `--{name}`: '+(', '.join(info['choices']) or str(info['default']))+'.\n')
    md.append('\nNamed scalability combinations (variant → controller / PID executor / physics implementation):\n\n'+''.join(f'- `{row[0]}` → '+ ' / '.join('`'+v+'`' for v in row[1:])+'.\n' for row in variant_rows()))
    md+=['\n'+audit['execution_scope']+'\n\nAll 27 selector combinations passed YAML/CLI loading equivalence checks; that is not a flight test. New protocol fields were added after the preserved measurements; no timings were rerun.\n\n## Recorded protocols\n\n']
    for key,m in METHODS.items():
        content.append('<details><summary>'+esc(m['title'])+'</summary>'+method_html(output,key)+'</details>')
        md += [f'### {m["title"]}\n\n{m["question"]}\n\nTesting scripts: '+', '.join('`'+s+'`' for s in m['scripts'])+f'\n\n```sh\n{m["command"]}\n```\n\n',
               '| Swept parameter | Values |\n|---|---|\n'+''.join(f'| {k} | {v} |\n' for k,v in m['swept'].items())+'\n',
               '| Fixed parameter | Value |\n|---|---|\n'+''.join(f'| {k} | {v} |\n' for k,v in m['fixed'].items())+'\n'+m['caveat']+'\n\n']
    content.append('</section><section id="figures"><h2>Annotated figures</h2><p>Bars/lines describe measured cases; min–max bands are not confidence intervals. Use the direction label on each figure. Red crosses retain failed checks.</p><div class="filters">'+''.join(f'<button data-filter="{key}" class="{"active" if key=="all" else ""}">{label}</button>' for key,label in [('all','All figures'),('controller-benchmark','Initial study'),('scalability-centralised','Scaling study'),('accuracy','Accuracy'),('resources','Resources'),('profiling','Profiling')])+'</div>')
    md.append('## Annotated figures\n\n')
    displayed=[]
    for i,f in enumerate(FIGURES,1):
        base=Path('studies')/f['study'];image=base/(f['name']+'.png')
        if not (output/image).is_file():continue
        displayed.append(f)
        links=[f'<a href="{(base/(f["name"]+".png")).as_posix()}">PNG</a>',f'<a href="{(base/(f["name"]+".svg")).as_posix()}">SVG</a>']
        links += [f'<a href="{(base/name).as_posix()}">{esc(name)}</a>' for name in f['data'] if (output/base/name).exists()]
        methods=' · '.join(f'<a href="#method-{key}" class="method-jump">{esc(METHODS[key]["title"])}</a>' for key in f['methods'])
        content.append(f'<article class="figure" id="figure-{i}" data-study="{f["study"]}" data-category="{f["category"]}"><span class="eyebrow">Figure {i:02d} · {esc(f["study"])}</span><h3>{esc(f["title"])}</h3><span class="direction">{esc(f["direction"])}</span><a href="{image.as_posix()}"><img loading="lazy" src="{image.as_posix()}" alt="{esc(f["title"])}"></a><dl class="caption"><dt>Shows</dt><dd>{esc(f["shows"])}</dd><dt>How tested</dt><dd>{methods} — scripts, fixed parameters and sweeps</dd><dt>Takeaway</dt><dd>{esc(f["conclusion"])}</dd></dl><p class="links">'+ ' · '.join(links)+'</p></article>')
        md.append(f'### Figure {i:02d}: {f["title"]}\n\n![{f["title"]}]({image.as_posix()})\n\n**Shows:** {f["shows"]}\n\n**Direction:** {f["direction"]}\n\n**Method:** '+', '.join(METHODS[k]['title'] for k in f['methods'])+f' (protocols above).\n\n**Conclusion:** {f["conclusion"]}\n\n')
    content.append('</section><section id="profiles"><h2>Interactive flame charts and call tables</h2><p><strong>Reading a timeline:</strong> horizontal position is elapsed time; vertical nesting is the call stack. <strong>Reading an aggregate flame graph:</strong> width is sampled cost/waiting, not execution order; height is stack depth. Neither higher stacks nor brighter colours mean better performance. Click blocks to zoom.</p><div class="cards">')
    for a in ATLASES:
        path=Path('studies')/a['study']/a['path']
        if not (output/path).exists():continue
        content.append(f'<article class="card"><h3><a href="{path.as_posix()}">{esc(a["title"])}</a></h3><p>{esc(a["shows"])}</p><p><strong>Takeaway:</strong> {esc(a["conclusion"])}</p></article>')
        md.append(f'### [{a["title"]}]({path.as_posix()})\n\n{a["shows"]}\n\n{a["conclusion"]}\n\n')
    content+=['</div></section><section id="evidence"><h2>Evidence, provenance and limitations</h2><p>Completed studies were moved intact; old <code>results/…</code> paths remain aliases. Original reports, manifests, hashes, recordings and archives are preserved. Pilot runs and unsupported profiler attempts remain separately labelled and never enter conclusions.</p>',
        table(['Study','Primary trials','Long accuracy','Full-flight follow-up','Original report'],[
            ('Initial controller study',len(old),'Not part of this study','24 separate serial ablations','studies/controller-benchmark/REPORT.md'),
            ('Scaling extension',len(scale),len(accuracy),len(flights),'studies/scalability-centralised/REPORT.md')]),
        '<ul><li><a href="studies/controller-benchmark/REPORT.md">Original controller report and tables</a> · <a href="studies/controller-benchmark/manifest.json">Original manifest</a></li><li><a href="studies/scalability-centralised/REPORT.md">Original extended report and tables</a> · <a href="studies/scalability-centralised/manifest.json">Extended manifest</a> · <a href="studies/scalability-centralised/validation/checks.json">Recorded validation</a></li><li><a href="configuration-audit.json">Current YAML/CLI audit</a> · <a href="relocation-inventory.json">Evidence preservation hashes</a> · <a href="figure-guide.json">Machine-readable figure guide</a> · <a href="protocols.json">Recorded protocols</a> · <a href="parameters.csv">Fixed/swept parameters CSV</a></li></ul><p class="note">Observed boundaries apply to these layouts, gains, hardware and ideal synchronous communication. Three timing repetitions are descriptive; one long accuracy run is not a robustness distribution. Regular large-count accuracy was measured only in short windows. No solver, contact, timestep or force-law simplification was introduced. See the memory and profiling protocols for their measurement exclusions.</p></section>']
    content.append('<footer>Generated from preserved evidence and an audited declarative configuration. Offline report: no external scripts, fonts or network requests. Hardware: Intel Core i7-1360P; software versions and source revisions are in each original manifest.</footer>')
    navigation=''.join(f'<a href="#{k}">{v}</a>' for k,v in [('start','Start here'),('configuration','YAML / CLI fields'),('methods','Tests & parameters'),('figures','Annotated figures'),('profiles','Flame charts'),('evidence','Raw evidence')])
    js="""document.querySelectorAll('[data-filter]').forEach(b=>b.addEventListener('click',()=>{document.querySelectorAll('[data-filter]').forEach(x=>x.classList.remove('active'));b.classList.add('active');document.querySelectorAll('.figure').forEach(f=>f.hidden=!(b.dataset.filter==='all'||f.dataset.study===b.dataset.filter||f.dataset.category===b.dataset.filter));}));document.querySelectorAll('.method-jump').forEach(a=>a.addEventListener('click',()=>{const m=document.querySelector(a.getAttribute('href'));if(m?.parentElement?.tagName==='DETAILS')m.parentElement.open=true;}));"""
    page='<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Modular UAV · Performance report</title><link rel="stylesheet" href="assets/report.css"></head><body><aside><div class="brand">MODULAR UAV RESEARCH</div><h2>Performance<br>report</h2><nav>'+navigation+'</nav></aside><main>'+''.join(content)+'</main><script>'+js+'</script></body></html>'
    (output/'index.html').write_text(page);(output/'REPORT.md').write_text(''.join(md))
    assets=output/'assets';assets.mkdir(exist_ok=True);shutil.copy2(Path(__file__).with_name('style.css'),assets/'report.css')
    (output/'figure-guide.json').write_text(json.dumps(displayed,indent=2))
    (output/'protocols.json').write_text(json.dumps(METHODS,indent=2))
    with (output/'parameters.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['experiment','kind','parameter','recorded_value'])
        for key,method in METHODS.items():
            for kind in ('fixed','swept'):
                writer.writerows((key,kind,name,value) for name,value in method[kind].items())
    (output/'configuration-audit.json').write_text(json.dumps(audit,indent=2))
    (output/'relocation-inventory.json').write_text(json.dumps(inventory,indent=2))
    (output/'build-info.json').write_text(json.dumps(dict(generated_at_utc=datetime.now(timezone.utc).isoformat(),
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),
        source_worktree_has_changes=bool(subprocess.check_output(['git','status','--porcelain'],cwd=root,text=True).strip()),
        historical_measurements_rerun=False,interface_smokes_excluded_from_reported_performance=True,
        configuration_audit_is_a_parser_check=True),indent=2))
    (output/'README.md').write_text('# Start here\n\nOpen [index.html](index.html) for the unified annotated report, or [REPORT.md](REPORT.md) for Markdown. `studies/` preserves the two original studies, `exploratory/` holds excluded pilots, `downloads/` preserves original ZIPs, `protocol-snapshots/` contains historical drivers, and `implementation/` records the current declarative interface.\n')


def run(cfg):
    output,inventory=consolidate(cfg);audit=configuration_audit();build(output,inventory,audit)
    if cfg.report_archive:archive(output)
    print('Unified report:',output/'index.html')
    print('Preserved study folders:',len(inventory),'| YAML/CLI combinations checked:',audit['yaml_cli_combinations_checked'])
    return 0
