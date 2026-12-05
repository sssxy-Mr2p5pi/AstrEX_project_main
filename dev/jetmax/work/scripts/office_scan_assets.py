"""Fetch native metric scans, preserving object identity, license, mesh and UV texture."""
import argparse
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import tarfile
import time
import urllib.request


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def triangle_signature(obj_file):
    """Ignore UVs, material names, face order, rigid pose and uniform scale."""
    import numpy as np
    vertices, triangles = [], []
    for line in obj_file.read_bytes().splitlines():
        if line.startswith(b'v '):
            vertices.append(tuple(map(float, line.split()[1:4])))
        elif line.startswith(b'f '):
            corners = [int(token.split(b'/')[0]) for token in line.split()[1:]]
            if len(corners) != 3 or min(corners) < 1:
                raise ValueError('expected indexed triangles in ' + str(obj_file))
            triangles.append(corners)
    points = np.asarray(vertices)[np.asarray(triangles) - 1]
    edges = np.sort(np.linalg.norm(points - np.roll(points, 1, axis=1), axis=2), axis=1)
    scale = edges.max()
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError('degenerate mesh in ' + str(obj_file))
    quantized = np.rint(edges / scale * 1_000_000).astype('<i8')
    order = np.lexsort(quantized.T[::-1])
    return hashlib.sha256(quantized[order].tobytes()).hexdigest()


def verify_asset_files(assets):
    geometry_split = {}
    rows = []
    for asset in assets:
        mesh = Path(asset['mesh'])
        usd = Path(asset['usd'])
        for path, recorded in ((mesh, 'mesh_sha256'), (Path(asset['texture']), 'texture_sha256'),
                               (usd, 'usd_sha256'), (usd.with_name('diffuse.jpg'), 'diffuse_sha256')):
            if sha(path) != asset[recorded]:
                raise ValueError('asset content changed: ' + str(path))
        signature = triangle_signature(mesh)
        if signature in geometry_split and geometry_split[signature] != asset['split']:
            raise ValueError('source geometry appears in multiple partitions: ' + asset['id'])
        geometry_split[signature] = asset['split']
        rows.append(dict(id=asset['id'], category=asset['category'], split=asset['split'],
                         role=asset['role'], mesh_sha256=asset['mesh_sha256'],
                         usd_sha256=asset['usd_sha256'], geometry_signature=signature))
    return dict(assets=len(rows), distinct_signatures=len(geometry_split), cross_partition_matches=0, rows=rows)


def acquire(source,directory):
    if directory.is_file():
        return
    partial=directory.with_suffix('.part')
    for i in range(5):
        try:
            with urllib.request.urlopen(source,timeout=45) as stream,partial.open('wb') as out:
                while block:=stream.read(1024*1024):
                    out.write(block)
                if stream.headers.get('Content-Length') and out.tell()!=int(stream.headers['Content-Length']):
                    raise OSError("incomplete asset download")
            with tarfile.open(partial) as tar:
                tar.getmembers()
            os.replace(partial,directory)
            return
        except (OSError,tarfile.TarError):
            if i==4:raise
            time.sleep(i+1)


def prepare(key,kind,split,index,folder,catalog):
    provider,name=key.split(':')
    target=folder/name
    target.mkdir(exist_ok=True)
    url=(f'https://storage.googleapis.com/kubric-public/assets/GSO/{name}.tar.gz' if provider=='g' else
         f'https://ycb-benchmarks.s3.amazonaws.com/data/google/{name}_google_16k.tgz')
    path=target/'scan.tgz'
    acquire(url,path)
    with tarfile.open(path) as tar:
        files=[m for m in tar.getmembers() if m.isfile()]
        ending='visual_geometry.obj' if provider=='g' else '/google_16k/textured.obj'
        entry=next(m for m in files if m.name.endswith(ending))
        if entry.size>80_000_000:raise ValueError(name)
        obj=tar.extractfile(entry).read()
        images=[m for m in files if m.name.lower().endswith(('.png','.jpg','.jpeg')) and
                ('texture' in m.name.lower() or 'albedo' in m.name.lower())]
        if not images:raise ValueError((name,[m.name for m in files]))
        texture=max(images,key=lambda m:m.size)
        if texture.size>100_000_000:raise ValueError(name)
        image=tar.extractfile(texture).read()
    (target/'scan.obj').write_bytes(obj)
    image_file=target/('albedo'+Path(texture.name).suffix.lower())
    image_file.write_bytes(image)
    v=[tuple(map(float,line.split()[1:4])) for line in obj.splitlines() if line.startswith(b'v ')]
    lo=[min(col) for col in zip(*v)]
    hi=[max(col) for col in zip(*v)]
    size=[h-l for l,h in zip(lo,hi)]
    if not all(.005<d<.65 for d in size):
        raise ValueError((name,size))
    if provider=='g':
        bounds=catalog[name]['kwargs']['bounds']
        if any(abs(measured-(b-a))>.001 for measured,a,b in zip(size,*bounds)):
            raise ValueError(('unexpected mesh units or axes',name,size,bounds))
    return dict(id=name,category=kind,split=split,role=('oversize' if index==2 else 'within_width') if split=='test' else split,
                provider='Google Scanned Objects' if provider=='g' else 'YCB',url=url,
                license=catalog[name]['license'] if provider=='g' else 'YCB object scan; see ycbbenchmarks.com',
                archive_sha256=sha(path),mesh_sha256=sha(target/'scan.obj'),texture_sha256=sha(image_file),
                mesh=str(target/'scan.obj'),texture=str(image_file),lo_m=lo,hi_m=hi,size_m=size,scale=1.)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('split',type=Path)
    p.add_argument('catalog',type=Path)
    p.add_argument('directory',type=Path)
    args=p.parse_args()
    cfg=json.loads(args.split.read_text())
    catalog=json.loads(args.catalog.read_text())['assets']
    args.directory.mkdir(exist_ok=True)
    tasks=[(key,kind,split,i,args.directory,catalog) for kind,groups in cfg.items()
           for split,ids in groups.items() for i,key in enumerate(ids)]
    if len({row[0] for row in tasks})!=len(tasks):raise ValueError("split collision")
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        futures=[pool.submit(prepare,*row) for row in tasks]
        rows=[f.result() for f in futures]
    if len({r['mesh_sha256'] for r in rows})!=len(rows):raise ValueError('duplicate original mesh')
    (args.directory/'assets.json').write_text(json.dumps(rows,indent=2)+'\n')


if __name__=='__main__':
    main()
