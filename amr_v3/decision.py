from pathlib import Path
import openpyxl as xl,json,csv,collections,numpy as np
from openpyxl.styles import PatternFill,Font
from plugins import GROUPS
from storage import digest
from holdout import core_hashes
d=Path('reports/final')
f=json.load(open('results/freeze.json'))
assert f['source_hashes']==core_hashes()
runs=[json.loads(x) for x in open('results/P10/ledger.jsonl')]
assert all(r['freeze_hash']==digest(f) for r in runs)
assert [(r['map_id'],r['seed'],r['group']) for r in runs]==list(map(tuple,f['schedule']))
b=xl.load_workbook(d/'AMR_results.xlsx')
s=b.create_sheet('32_保留集決策')
b.active=s
s.append(['組別','全域規劃','局部控制','驗證通過數 / 6','H1 抵達','H1 可行','H2 抵達','H2 可行','抵達 / 194','可行 / 194','可行比例','成功平均橫偏 cm','成功平均時間 s','成功平均最小淨空 cm','碰撞','介入'])
notes=['# AMR 導航實驗結果','兩圖各 97 顆配對種子，Kinematic Simulation，Proposed。G6 的完整可行率最高。G3 僅通過 5/6 驗證任務，保留作診斷。H1、H2 為兩種固定合成場景，比例只描述這兩張圖。','|組別|全域|局部|抵達 /194|可行 /194|可行率|橫偏 cm|時間 s|淨空 cm|','|---|---|---|---:|---:|---:|---:|---:|---:|']
for g,(p,c) in GROUPS.items():
 a=[x for x in runs if x['group']==g];ok=[x for x in a if x['success']]
 k=sum(x['feasible'] for x in a)
 m=[float(np.mean([x[key] for x in ok]))*u for key,u in [('cte_rmse_m',100),('navigation_time_s',1),('clearance_lower_m',100)]]
 p={'Grid':'自建 A*','Hybrid':'Hybrid A*＋距離場與骨架','PaperGrid':'Voronoi 加權 A*'}.get(p,p)
 if g=='G7':c='PID＋MPC 修正版'
 s.append([g,p,c,f['selected'][g]['valid_cases'],*[sum(x[key] for x in a if x['map_id']==mid) for mid in ('H1','H2') for key in ('success','feasible')],len(ok),k,k/194,*m,sum(x['collision_count'] for x in a),sum(x['monitor_count'] for x in a)])
 notes.append(f'|{g}|{p}|{c}|{len(ok)}|{k}|{k/194:.1%}|{m[0]:.2f}|{m[1]:.2f}|{m[2]:.2f}|')
for j,c in enumerate(s[1]):
 c.font=Font(color='FFFFFF',bold=True);c.fill=PatternFill('solid',fgColor='154860')
 s.column_dimensions[c.column_letter].width=[12,35,25][j] if j<3 else 23
for i in range(2,11):
 s['K'+str(i)].number_format='0.0%'
 for col in 'LMN':s[col+str(i)].number_format='0.00'
s.freeze_panes='D2'
for line in ['G7 的 131 次抵達皆超過假設地面角加速度限制。其餘 32 次監督停車、31 次只有估計姿態達標。','G3 驗證未全過，只作診斷。均值限成功樣本，完整可行另含地面運動與時間限制。','模擬使用假設外框與動態限制。詳見 28_selection、29_holdout_by_map 與 31_底盤。']:
 s.append([line]);s.merge_cells(start_row=s.max_row,end_row=s.max_row,start_column=1,end_column=15)
b.save(d/'AMR_decision.xlsx')
assert xl.load_workbook(d/'AMR_decision.xlsx',read_only=True).active['J7'].value==188
notes+=['','均值限抵達任務。G7 的 131 次抵達皆因輪滑模型下的地面角加速度峰值 2.427–2.598 rad/s² 超過假設 2.4 rad/s² 限制。致動命令合規且無回呼超期。其餘 32 次監督停車，31 次僅估計位置或航向達標。訓練和驗證只有一階延遲，保留集加入全部擾動。不得回頭用保留集調參。','MATLAB 與本機 Humble 插件，外框、動態限制待辨識。各次資料位於 results/<run_id>。程式、參數和原始時序見各階段 _sources、run_config.json、ticks.csv.gz。','[完整工作簿](reports/final/AMR_decision.xlsx) · [結果圖](reports/final/AMR_report.pdf) · [數學驗證](reports/math_validation_report.md) · [復現](reports/final/reproducibility_manifest.md) · [失敗原因](reports/final/failure_analysis.md) · [場景](reports/maps/AMR_maps.pdf)']
Path('README.md').write_text('\n'.join(notes))
print(*notes[4:13],sep='\n')
