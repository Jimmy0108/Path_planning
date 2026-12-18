"""Immutable run directories, reproducibility metadata and raw paths (SI, rad)."""
from pathlib import Path
from datetime import datetime,timezone
import os,sys,hashlib,json,subprocess,time,resource,platform
import numpy as np
from plugins import CFG,A,V,W,C
ROOT=Path('results')
def utc():
    """Return a UTC timestamp, ISO 8601."""
    return datetime.now(timezone.utc).isoformat(timespec='microseconds')
def normalize(value):
    """Convert arrays/scalars to JSON, undefined numeric fields to null."""
    if isinstance(value,dict):return {k:normalize(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [normalize(v) for v in value]
    if isinstance(value,np.ndarray):return normalize(value.tolist())
    if isinstance(value,np.generic):return normalize(value.item())
    if isinstance(value,Path):return str(value)
    if isinstance(value,float) and not np.isfinite(value):return None
    return value
def digest(data):
    """Stable SHA256 of bytes or canonical JSON."""
    if not isinstance(data,bytes):data=json.dumps(normalize(data),sort_keys=True,ensure_ascii=False,separators=(',',':'),allow_nan=False).encode()
    return hashlib.sha256(data).hexdigest()
def dump(path,obj):
    """Write a new UTF-8 JSON document, never replace a result."""
    with Path(path).open('x',encoding='utf-8') as f:json.dump(normalize(obj),f,indent=2,ensure_ascii=False,allow_nan=False)
def sources():
    """Return file hashes for this run version, no git checkout assumed."""
    files=[f for glob in ('*.py','*.sh','matlab/*','native/*','configs/*','build/amr*.so','tests/*.py') for f in Path('.').glob(glob) if f.is_file()]
    return {str(f):digest(f.read_bytes()) for f in sorted(files)}
def snapshot(stage):
    """Retain exact code/config/extension files once per stage (hard copies)."""
    target=ROOT/stage/'_sources'
    target.mkdir(exist_ok=False,parents=True)
    hashes=sources()
    for name,h in hashes.items():
        dst=target/name;dst.parent.mkdir(parents=True,exist_ok=True)
        data=Path(name).read_bytes()
        assert digest(data)==h
        dst.write_bytes(data)
    dump(target/'sha256.json',hashes)
    dump(target/'metadata.json',dict(timestamp_utc=utc(),source_hash=digest(hashes),command=sys.argv,
            python=platform.python_version(),platform=platform.platform(),git_commit=None,git_status='no repository',
            protocol=CFG,dependency_manifest='../audit/dependency_manifest.txt'))
    return digest(hashes)
def platform_state():
    """Sample host state (kHz, deg C, MB); no inference about embedded hardware."""
    def get(file):
        try:return Path(file).read_text().strip()
        except OSError:return None
    cpu='/sys/devices/system/cpu/cpu0/cpufreq/'
    t=get('/sys/class/thermal/thermal_zone3/temp')
    return dict(cpu0_khz=get(cpu+'scaling_cur_freq'),cpu_governor=get(cpu+'scaling_governor'),
            cpu_package_degC=float(t)/1000 if t else None,host_load_1m=os.getloadavg()[0],
            process_peak_RSS_MiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,
            hardware='Ubuntu x86_64 i5-1145G7E CPU only',gpu_usage=None,power_w=None)
def save_path(path,arr):
    """Save variable-length pose arrays m, m, rad; zero rows for no path."""
    with Path(path).open('x') as f:np.savetxt(f,np.asarray(arr).reshape(-1,3),delimiter=',',header='x_m,y_m,theta_rad',comments='',fmt='%.12g')
def plot_route(out,world,plans,trace=None):
    """Write lightweight SVG plan/result in world coordinates m, only executed positions."""
    w,h=world.width,world.height
    svg=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="780" height="{780*h/w:.1f}">',
         f'<rect width="{w}" height="{h}" fill="#f5f8fa"/><g transform="translate(0 {h}) scale(1 -1)">']
    for x,y,X,Y in world.rects:
        svg.append(f'<rect x="{x:g}" y="{y:g}" width="{X-x:g}" height="{Y-y:g}" fill="#293c51"/>')
    curves=list(zip(plans,('#c4831a','#0d719e')))
    if trace is not None:curves.append((trace,'#d44068'))
    for arr,color in curves:
        if arr is None or len(arr)==0:continue
        stride=max(1,len(arr)//380)
        pts=' '.join(f'{pt[0]:.3f},{pt[1]:.3f}' for pt in list(arr[::stride])+[arr[-1]])
        svg.append(f'<polyline points="{pts}" stroke="{color}" stroke-width=".043" fill="none"/>')
    for p,c in ((world.start,'#008570'),(world.goal,'#713984')):
        svg.append(f'<circle cx="{p[0]:g}" cy="{p[1]:g}" r=".11" fill="{c}"/>')
    svg.append('</g></svg>')
    Path(out).write_text(''.join(svg))
def begin(stage,rid,source_hash,world,experiment,group,settings,level='Offline',seed=401,evidence='Proposed'):
    """Return fresh run directory and base record. Seeds are integers, poses m and rad."""
    folder=ROOT/stage/rid;folder.mkdir(parents=True,exist_ok=False)
    base=dict(run_id=f'{stage}/{rid}',timestamp_utc=utc(),stage=stage,experiment=experiment,group=group,
              map_id=world.id,map_hash=world.map_hash,route=world.idx,seed=int(seed),
              seed_map=CFG['simulator']['seed_map'],seed_dynamic=10000+seed,seed_sensor=20000+seed,
              seed_optimizer=CFG['simulator']['seed_optimizer'],seed_controller=30000+seed,
              evidence=evidence,level=level,code_hash=source_hash,git_commit=None)
    cfg=dict(protocol=CFG,start=world.start,goal=world.goal,geometry_assumptions='ASSUMED',
             footprint_m=(np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*[A['length_m']/2,A['width_m']/2]),
             map_file=f'inputs/{world.id}.mat',rectangles_m=world.rects,settings=settings)
    base['config_hash']=digest(cfg)
    dump(folder/'run_config.json',dict(**base,**cfg,host=platform_state()))
    return folder,base
def finish(folder,row):
    """End a run, including unsuccessful outcomes. Return JSON-compatible record."""
    row=normalize(row)
    dump(folder/'metrics.json',row)
    with (folder/'run.log').open('x') as f:
        print(row['timestamp_utc'],row['run_id'],row['evidence'],row['level'],file=f)
        print('success',row['success'],'reason',row.get('failure_reason'),file=f)
        for key in ['solver_status','monitor_count','fallback','fallback_reason','interface_mismatch']:
            if key in row:print(key,row[key],file=f)
    return row
