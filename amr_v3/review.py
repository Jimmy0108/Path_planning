from pathlib import Path
import numpy as np,json,gzip,csv,collections,math
from scipy.io import loadmat
from optimize import mission,score,OPT
from plugins import GROUPS
from inference import read
from openpyxl import Workbook,load_workbook
from openpyxl.styles import PatternFill,Font
from openpyxl.utils import get_column_letter
D=Path('reports/review');D.mkdir(exist_ok=True)
names=['M1','M2','M3','M4','M5','M6','Crowd','Door','Block','Test','H1','H2']
titles='直線走廊 狹窄轉角 交錯迷宮 合成病房 密集障礙 行人橫穿 多人繞行 設施門 狹門負對照 除錯場景 偏移通道 U形繞行'.split()
maps={}
for m,t in zip(names,titles):
 a=loadmat('inputs/'+m+'.mat');maps[m]=dict(t=t,w=float(a['W']),h=float(a['H']),walls=a['R'].tolist(),pairs=a['pairs'].tolist())
print(maps['H2']['pairs'])
a=read('P10');assert len(a)==1746
b=Workbook();b.remove(b.active)
def sheet(title,head,rows):
 s=b.create_sheet(title);s.append(head.split())
 for r in rows:s.append(r)
 s.freeze_panes='C2';s.auto_filter.ref=s.dimensions
 for j,c in enumerate(s[1],1):
  c.font=Font(color='FFFFFF',bold=True);c.fill=PatternFill('solid',fgColor='154860')
  s.column_dimensions[get_column_letter(j)].width=max(15,len(c.value)*2+3,min(64,max(len(str(r[j-1])) for r in rows)+3))
 for row in list(s.rows)[1:]:
  for c in row:
   if isinstance(c.value,float):c.number_format='0.0000'
def J(r):
 return score(mission(dict(r,feasible=True))[0])
def reason(r):
 return {'':'通過','ground_disturbance_limit':'地面運動超限','monitor_stop':'監督停車','controller_exception':'無有效控制軌跡','estimated_goal_only':'終點角度超差'}.get(r.get('infeasibility'),r.get('infeasibility'))
def clip(r):
 p=Path('results')/r['run_id'];cfg=json.load(open(p/'run_config.json'))
 assert json.load(open(p/'metrics.json'))==r
 with gzip.open(p/'ticks.csv.gz','rt') as f:
  q=list(csv.DictReader(f))
 assert len(q)==r['ticks']
 def arr(z):return [round(float(z[k]),4) for k in ['x_m','y_m','theta_rad','actual_v','clearance_lower_m']]+[int(float(z['stage'])),int(float(z['door_closed']))]
 tr=[arr(z) for z in q]
 if tr:tr.append([float(q[-1][k]) for k in ['x_next_m','y_next_m','theta_next_rad']]+tr[-1][3:])
 ref=[[float(z['x_m']),float(z['y_m'])] for z in csv.DictReader(open(p/'reference.csv'))]
 return dict(g=r['group'],m=r['map_id'],id=r['run_id'],s=cfg['start'],e=cfg['goal'],tr=tr,ref=ref,actors=cfg['settings']['truth']['tracks_m_m_radius_vx_vy'],status=reason(r),ok=r['feasible'],peak=int(np.argmax(abs(np.diff([0]+[float(z['actual_omega']) for z in q])))) if q else -1)
sets={'最佳選例':[],'失敗例':[]};rows=[];best=[];details=[]
for g,(p,c) in GROUPS.items():
 rr=[r for r in a if r['group']==g];ok=[r for r in rr if r['success']];good=[r for r in rr if r['feasible']]
 win=min(good or ok,key=J);sets['最佳選例'].append(clip(win))
 bad=next((r for r in rr if r['monitor_count']),next(r for r in rr if not r['feasible']))
 sets['失敗例'].append(clip(bad))
 best.append([g,win['run_id'],reason(win),J(win),win['navigation_time_s'],100*win['cte_rmse_m'],100*win['clearance_lower_m'],win['alpha_peak_radps2'],bad['run_id']])
 for mid in ['合計','H1','H2']:
  y=[r for r in rr if mid=='合計' or r['map_id']==mid];z=[r for r in y if r['success']]
  v=collections.Counter(r['infeasibility'] for r in y)
  rows.append([g,mid,p,c,len(y),len(z),v[''],100*v['']/len(y),*[v[k] for k in ['estimated_goal_only','ground_disturbance_limit','monitor_stop','controller_exception']],*[np.mean([r[k] for r in z])*u for k,u in [('cte_rmse_m',100),('navigation_time_s',1),('clearance_lower_m',100),('jerk_rms_mps3',1)]],min(r['clearance_lower_m'] for r in y)*100])
 for r in rr:
  if not r['feasible']:details.append([g,r['run_id'],reason(r),100*r['terminal_error_m'],math.degrees(r['terminal_error_rad']),r['alpha_peak_radps2'],r['clearance_lower_m'],r['controller_error']])
sheet('保留集','組別 地圖 全域 控制 排程 抵達 可行 可行率_pct 角度超差 地面超限 監督停車 插件例外 平均橫偏_cm 平均時間_s 平均最小淨空_cm Jerk_mps3 全部最差淨空_cm',rows)
sheet('動畫選例','組別 選例 狀態 加權J 時間_s 橫偏_cm 淨空_cm 峰值角加速度 失敗案例',best)
sheet('不可行明細','組別 run_id 原因 末端位置_cm 航向_deg 峰值角加速度 最小淨空_m 例外內容',details)
sheet('讀表','項目 解釋',[[k,v] for k,v in [('歸因','Proposed，合成差速 Kinematic Simulation。動畫為 Kinematic Replay。'),('樣本','各圖 97 個配對種子。平均值以抵達樣本計，最差淨空涵蓋所有執行。'),('選例','各組完整可行的最低 J。G7 僅以抵達案例計算診斷分數，無合格解。'),('資格','G3 驗證僅 5/6，僅作診斷。地面角加速度上限 2.4 rad/s² 為假設。'),('評分',str(OPT['weights'])),('尺度',str(OPT['engineering_scales']))]])
for f in ['selection','validation','optimization_summary','sensitivity','eq24','eq24_segments','inventory']:
 with open('reports/tables/'+f+'.csv',encoding='utf-8-sig') as h:
  it=csv.reader(h);head=next(it)
  def num(x):
   try:return float(x)
   except:return x
  sheet(f,' '.join(head),[[num(x) for x in r] for r in it])
b.save(D/'review.xlsx')
dev=read('P5')+[r for r in read('P6') if r['model']=='corrected_delta'];ev=read('P8')
for m in names:
 if m in ['Block','Test']:continue
 for i in range(1,4 if m in names[:5] else 2):
  for sc in (['reactive','yield'] if m in ('M6','Crowd') else ['door_valid','door_stale','door_timeout'] if m=='Door' else ['']):
   rr=[r for r in (ev if sc else a if m.startswith('H') else dev) if r['map_id']==m and r['route']==i and r['mode']=='shared' and r['seed'] in [401,2001] and (not sc or sc==r['scenario'])]
   assert len(rr)==9
   sets[m+' '+(sc or str(i))]=[clip(r) for r in sorted(rr,key=lambda r:r['group'])]
data=json.dumps([maps,sets],ensure_ascii=False,separators=(',',':'),allow_nan=False)
(D/'review.html').write_text(Path('viewer.html').read_text().replace('DATA_HERE',data))
print(len(sets),len(details),len(data),len(load_workbook(D/'review.xlsx',read_only=True).sheetnames))
