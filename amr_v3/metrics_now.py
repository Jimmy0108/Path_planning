import csv,json,collections,openpyxl as xl,numpy as np
from pathlib import Path
from openpyxl.styles import PatternFill,Font
from openpyxl.utils import get_column_letter
from inference import read,wilson
from baseline import write_rows
dest=Path('reports/indicators');dest.mkdir(exist_ok=True)
w=xl.Workbook();w.remove(w.active)
def sheet(name,rows):
 s=w.create_sheet(name);s.append(list(rows[0]))
 for row in rows:s.append(list(row.values()))
 s.freeze_panes='C2';s.auto_filter.ref=s.dimensions
 for c in s[1]:
  c.fill=PatternFill('solid',fgColor='154860');c.font=Font(color='FFFFFF',bold=True)
  s.column_dimensions[get_column_letter(c.column)].width=max(18,len(c.value)*2+3)
 for line in list(s.rows)[1:]:
  for c in line:
   if isinstance(c.value,float):c.number_format='0.00000'
 write_rows(dest/(name+'.csv'),rows)
def make(label,rr):
 ok=[r for r in rr if r['success']];ex=[r for r in rr if r.get('ticks')]
 n=sum(r['failure_reason']!='Eq34_omega_N_undefined' for r in rr);lo,hi=wilson(len(ok),n)
 def mean(k,rows=ok):
  a=[r[k] for r in rows if r.get(k)!=None];return float(np.mean(a)) if a else None
 plans={r['plan_key']:r['planning_ms'] for r in rr}
 return dict(組別=label,排程=len(rr),有效分母=n,執行=len(ex),成功=len(ok),完整可行=sum(r['feasible'] for r in rr),成功率_pct=100*len(ok)/n if n else None,Wilson低=lo,Wilson高=hi,路長_m=mean('length_m'),行駛_m=mean('distance_m'),時間_s=mean('navigation_time_s'),橫偏_m=mean('cte_rmse_m'),航向_rad=mean('yaw_rmse_rad'),速度_mps=mean('velocity_rmse_mps'),Jerk_mps3=mean('jerk_rms_mps3'),規劃P95_ms=float(np.percentile(list(plans.values()),95)),獨立計畫=len(plans),控制P95均值_ms=mean('compute_p95_ms'),回呼P95均值_ms=mean('callback_p95_ms'),平均最小淨空_m=mean('clearance_lower_m'),執行最差淨空_m=min((r['clearance_lower_m'] for r in ex),default=None),碰撞=sum(r['collision_count'] for r in ex),介入=sum(r['monitor_count'] for r in ex),CPU_pct=mean('cpu_process_mean_pct'),GPU_pct=None,RSS_MiB=mean('memory_mean_MiB'),超期次數=sum(r['deadline_misses'] for r in ex),evidence=rr[0]['evidence'],level='/'.join(sorted(set(r['level'] for r in rr))))
p5=read('P5');p6=read('P6')
for mode in ['shared','native','fixed']:
 rows=p5+[r for r in p6 if r['model']=='corrected_delta']
 t=[make(g,[r for r in rows if r['group']==g and r['mode']==mode]) for g in sorted(set(r['group'] for r in rows if r['mode']==mode))]
 sheet(mode,t)
 if mode=='shared':
  for r in t:print(*[round(x,4) if type(x)==float else x for x in list(r.values())[:21]])
for stage in ['P6','P6_PID','P6_segments','P3_control','P3_LHS','P4_control','P4_recovery','P5_MPPI','P7','P8']:
 rr=read(stage);parts=collections.defaultdict(list)
 if stage=='P5_MPPI':rr+=[r for r in p5 if r['group'] in ['G4','G9']]
 for r in rr:
  key='_'.join(filter(None,[r['group'],r['map_id'] if stage in ['P7','P8','P3_LHS'] else '',r['mode'],r.get('variant') or r.get('model') or r['smoother']]))
  parts[key].append(r)
 sheet(stage,[make(k,v) for k,v in sorted(parts.items())])
sheet('判讀',[{'項目':k,'定義':v} for k,v in [('範圍','合成差速運動學。G7 取 P6 corrected_delta，其餘為 P5，固定模式無 G7。'),('統計','連續均值限成功任務，最差淨空、介入、碰撞、超期含全部已執行。Wilson 為 0 至 1。'),('延遲','規劃按 plan_key 去重，門為兩段合計。控制為各成功任務 P95 均值，僅本機插件或控制器。'),('資源','CPU 以單核心為 100%，RSS 為程序記憶體。GPU 未量測。'),('MPPI','前三頁為 401 種子，P5_MPPI 含所有 30 種子。P6 嚴格原式不可執行。')]])
w.save(dest/'AMR_metrics.xlsx')
