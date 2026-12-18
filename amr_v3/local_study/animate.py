"""Create standalone synchronized 20 Hz replay from actual pilot samples."""
import json,csv,gzip
from pathlib import Path
from scipy.io import loadmat
from collections import defaultdict
sets=defaultdict(list);maps={}
for stage in ['Events','Ideal','Stress']:
 for r in map(json.loads,open('results/'+stage+'/ledger.jsonl')):
    if r['seed']!=501:continue
    m=r['map_id'];i=r['route'];a=loadmat('inputs/'+m+'.mat')
    maps[m]=dict(w=float(a['W']),h=float(a['H']),t={'M1':'走廊','M2':'轉角','M3':'迷宮','M4':'病房','M5':'密集障礙','M6':'通道','Crowd':'多人繞行'}[m],pairs=a['pairs'].tolist(),walls=a['R'].tolist())
    d=Path('results')/r['run_id']
    cfg=json.load(open(d/'run_config.json'));events=json.load(open(d/'events.json'))
    with gzip.open(d/'ticks.csv.gz','rt') as f:
        rr=list(csv.DictReader(f))
    def sample(z):
        return [round(float(z[k]),4) for k in ['x_m','y_m','theta_rad','actual_v','clearance_lower_m','stage','door_closed']]
    tr=[sample(z) for z in rr]
    tr.append([float(rr[-1][k]) for k in ['x_next_m','y_next_m','theta_next_rad']]+tr[-1][3:])
    ref=[[float(z['x_m']),float(z['y_m'])] for z in csv.DictReader(open(d/'reference.csv'))]
    evt=next((e for e in events if e['state']=='DETOUR'),{})
    label={'blocked_lane':'靜止阻擋','yield':'動態行人','native0':'理想・原生','shared0':'理想・共同停靠','shared1':'一階響應','shared2':'加雜訊','shared4':'加延遲及掉幀','shared5':'全擾動'}[r['variant']]
    status={'':'可行','ground_disturbance_limit':'地面超限','estimated_goal_only':'終點超差','timeout':'逾時','monitor_stop':'監督停車','controller_exception':'控制例外'}.get(r['infeasibility'],r['infeasibility'])
    sets[f'{m} {i}  {label}'].append(dict(g=r['group'],m=m,id=r['group'],s=cfg['start'],e=cfg['goal'],tr=tr,ref=ref,actors=cfg['settings']['truth']['tracks_m_m_radius_vx_vy'],status=status,ok=r['feasible'],start=evt.get('t_s',999),bypass=evt.get('path_xy_m',[])))
assert len(sets)==41
for rr in sets.values():
    assert len(rr)==3;rr.sort(key=lambda r:r['g'])
lines=Path('../viewer.html').read_text().splitlines()
for i,z in enumerate(lines):
 if z.startswith('const groups='):lines[i]="const groups=['弧長 + PID/MPC','RPP 參考 + PID/MPC','候選軌跡 + PID/MPC'];"
 if "$('note').textContent" in z:lines[i]=" $('note').textContent='種子 501  /  三組共用全域路徑與底盤限制。紫線表示已選擇的局部繞行。雙擊以外的單次點選可放大。';"
 if z.startswith('show(location'):lines[i]="show(Object.keys(sets)[0]);"
html='\n'.join(lines).replace('slice(1)-1','slice(1)-10').replace('21vh','37vh').replace("if(z)line(r.tr","if(T>=r.start)line(r.bypass,'#a841bd',.095);if(z)line(r.tr").replace('雙擊以外的單次點選可放大','點選畫面可放大').replace("r.id+(z?", "r.id+(z?").replace("+T.toFixed(2)","+(['追蹤','停靠','禮讓','等待','停車','制動','例外','切換'][z[5]])+' '+T.toFixed(2)")
html=html.replace('DATA_HERE',json.dumps([maps,sets],ensure_ascii=False,allow_nan=False,separators=(',',':')))
Path('reports/replay.html').write_text(html)
print(len(sets),'scenes',len(html),'bytes')
