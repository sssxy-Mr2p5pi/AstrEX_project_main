#!/usr/bin/env python3
"""Read-only comparison of protected main against the worktree bootstrap."""
import argparse, hashlib, json, os, stat, subprocess
from pathlib import Path

ROOT=Path(__file__).resolve().parents[4]

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''): h.update(chunk)
    return h.hexdigest()

def run(output):
    baseline=json.loads((ROOT/'dev/jetmax/evidence/bootstrap/main-before.json').read_text())
    source=Path(baseline['source_root']); changed=[]
    for row in baseline['files']:
        path=source/row['path']; actual={}
        if path.is_symlink(): actual={'type':'symlink','target':os.readlink(path)}
        elif path.is_file():
            info=path.stat(); actual={'type':'file','size':info.st_size,'mode':stat.S_IMODE(info.st_mode),'sha256':digest(path)}
        elif path.is_dir(): actual={'type':'directory'}
        else: actual={'type':'missing'}
        differs={key:{'before':value,'after':actual.get(key)} for key,value in row.items()
                 if key!='path' and value!=actual.get(key)}
        if differs: changed.append({'path':row['path'],'changes':differs})
    env=dict(os.environ,GIT_OPTIONAL_LOCKS='0')
    head=subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'],text=True,env=env).strip()
    index=digest(source/'.git/index')
    out={'source_root':str(source),'checked_files':len(baseline['files']),
         'head_before':baseline['head'],'head_after':head,'head_unchanged':head==baseline['head'],
         'index_before':baseline['index_sha256'],'index_after':index,'index_unchanged':index==baseline['index_sha256'],
         'changed_files':changed,'status':'PASS' if not changed and head==baseline['head'] and index==baseline['index_sha256'] else 'REVIEW'}
    output.parent.mkdir(parents=True,exist_ok=True);output.write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in out.items() if k!='changed_files'},ensure_ascii=False))
    if changed: print(json.dumps(changed,ensure_ascii=False))
    return 0 if out['status']=='PASS' else 1

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    raise SystemExit(run(parser.parse_args().output))
