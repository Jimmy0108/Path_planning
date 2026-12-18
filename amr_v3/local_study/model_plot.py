"""Paired pilot overview, separate denominators."""
from pathlib import Path
import csv,matplotlib.pyplot as plt
p=Path('reports/model11');rr=list(csv.DictReader(open(p/'results.csv',encoding='utf-8-sig')))
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False})
fig,axes=plt.subplots(2,3,figsize=(13,7.5))
for ax,(metric,unit) in zip(axes.flat,[('valid','完整可行率 (%)'),('global_ref_cm','橫向 RMSE (cm)'),('navigation_time_s','任務時間 (s)'),('clearance_lower_m','平均最小淨空 (m)'),('jerk_rms_mps3','Jerk RMS (m/s³)'),('resource_ms','每趟運算成本 (ms)')]):
 for j,lab in enumerate(['G6','G6_guard','G11_base','G11_tuned_guard','G11_soft_guard']):
  a=next(r for r in rr if r['stage']=='stress' and r['model']==lab)
  z=float(a[metric])*(100/float(a['n']) if metric=='valid' else 1)
  bars=ax.bar(j,z,.73,color=['#243c58','#567d9a','#a2acb0','#d88439','#078775'][j])
  ax.bar_label(bars,fmt='%.3f' if z<10 else '%.1f',fontsize=10,padding=3)
 ax.set_yticks([]);ax.set_xticks(range(5),['G6','G6+','G11','G11 T+','G11 S+']);ax.set_title(unit,fontsize=12);ax.margins(y=.23)
fig.subplots_adjust(left=.03,right=.98,top=.86,bottom=.14,hspace=.45)
fig.suptitle('Hybrid A*   /   M2 轉角與 M4 病房全擾動配對比較',size=17,weight='bold')
fig.text(.04,.045,'T 為初篩選解，S 為降低 PID 增益版本，+ 為底盤響應預估限制與更嚴的停靠角度目標。每組 60 次，連續指標為各組可行樣本均值。\nProposed  ·  Kinematic Simulation     跨組共同可行樣本差值見工作簿 paired。',fontsize=10)
fig.savefig(p/'comparison.png',dpi=160)
