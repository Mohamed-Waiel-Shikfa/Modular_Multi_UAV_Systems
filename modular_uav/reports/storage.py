"""Move evidence intact, retain old-path aliases, and package the report."""
import hashlib
import os
import shutil
import zipfile
from pathlib import Path


def tree_hash(folder):
    h=hashlib.sha256();count=0
    for p in sorted(folder.rglob('*')):
        if p.is_file():
            h.update(str(p.relative_to(folder)).encode());h.update(p.read_bytes());count+=1
    return dict(files=count,sha256=h.hexdigest())


def relocate(source,destination):
    source=Path(source).absolute();destination=Path(destination).absolute()
    if not source.exists(): return None
    actual=source.resolve()
    if actual==destination.resolve(): return dict(source=str(source),destination=str(destination),**tree_hash(actual))
    if source.is_symlink(): raise ValueError(f'Refusing to move an unrelated alias: {source}')
    if destination.exists(): raise ValueError(f'Both source and destination exist: {source}, {destination}')
    if destination.is_relative_to(actual): raise ValueError('Report output cannot be nested inside an input study')
    before=tree_hash(source);destination.parent.mkdir(parents=True,exist_ok=True)
    shutil.move(str(source),str(destination))
    after=tree_hash(destination)
    if before!=after: raise RuntimeError('Evidence changed while relocating '+str(source))
    source.symlink_to(os.path.relpath(destination,source.parent),target_is_directory=True)
    return dict(source=str(source),destination=str(destination),**after)


def consolidate(cfg):
    output=Path(cfg.output_folder).resolve();output.mkdir(parents=True,exist_ok=True)
    inventory=[]
    for category,sources in [('studies',cfg.report_sources),('exploratory',cfg.report_exploratory_sources)]:
        for name in sources:
            source=Path(name).absolute();entry=relocate(source,output/category/source.name)
            if entry:inventory.append(entry)
            archive=source.with_suffix('.zip')
            if archive.is_file() and not archive.is_symlink():
                destination=output/'downloads'/(source.name+'-original.zip');destination.parent.mkdir(exist_ok=True)
                if destination.exists():raise ValueError('Archive already exists: '+str(destination))
                shutil.move(str(archive),str(destination));archive.symlink_to(os.path.relpath(destination,archive.parent))
    return output,inventory


def archive(output):
    destination=output.with_suffix('.zip');temp=destination.with_suffix('.tmp.zip')
    with zipfile.ZipFile(temp,'w',zipfile.ZIP_DEFLATED) as z:
        for file in sorted(output.rglob('*')):
            if file.is_file():z.write(file,Path(output.name)/file.relative_to(output))
    with zipfile.ZipFile(temp) as z:
        if z.testzip() is not None:raise RuntimeError('Report ZIP verification failed')
    temp.replace(destination)
    return destination
