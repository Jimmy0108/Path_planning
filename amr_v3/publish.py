"""Export a copy of the protocol with observed results and a compact Chinese report."""
import csv,json,sys,hashlib
from pathlib import Path
import openpyxl as xl
from openpyxl.styles import Font,PatternFill,Alignment
from openpyxl.utils import get_column_letter as col
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.font_manager import FontProperties
from collections import Counter
src,out=map(Path,sys.argv[1:]);out.mkdir(exist_ok=False)
def read(k):
    """Read a UTF-8 summary by name, preserving missing observations."""
    f=src/(k+'.csv')
    if not f.exists():return []
    with f.open(encoding='utf-8-sig') as h:return list(csv.DictReader(h))
def value(x):
    """Keep labels, convert measurements to numeric cells."""
    if not x:return None
    try:return int(x)
    except ValueError:
        try:return float(x)
        except ValueError:return x
counts=read('counts_and_means');inv=read('inventory')
final=any(r['stage']=='P10' for r in inv)
label='含凍結保留集' if final else '階段報告，尚未納入 P9 與 P10'
n=sum(int(r['scheduled']) for r in inv)
ticks=sum(int(r['total_ticks']) for r in inv)
book=xl.load_workbook(next(Path('..').glob('AMR*CodexReady.xlsx')))
def sheet(title,rows,keys=None):
    """Add labelled, filterable SI result columns in original order."""
    if not rows:return
    sh=book.create_sheet(title);sh.freeze_panes='C2';sh.sheet_view.showGridLines=False
    keys=keys or list(rows[0]);sh.append(keys)
    for r in rows:sh.append([value(r.get(k)) for k in keys])
    sh.auto_filter.ref=sh.dimensions
    for j,k in enumerate(keys,1):
        sh.column_dimensions[col(j)].width=max(14,min(60,max(len(str(r.get(k,''))) for r in rows[:60])+3),len(k)+3)
        cell=sh.cell(1,j);cell.fill=PatternFill('solid',fgColor='12475A');cell.font=Font(color='FFFFFF',bold=True)
        for i in range(2,len(rows)+2):
            c=sh.cell(i,j)
            if i%2==0:c.fill=PatternFill('solid',fgColor='EAF5F3')
            if isinstance(c.value,float):c.number_format='0.00%' if k in ['success_rate','wilson_low','wilson_high','miss_rate'] else '0.00000'
    sh.row_dimensions[1].height=28;sh.sheet_properties.pageSetUpPr.fitToPage=True
    sh.sheet_properties.tabColor='128582'
notes=[('進度',label),('總排程',str(n)),('控制時間點',str(ticks)),('開發比較','P2 負對照、P6 缺項及 P8 無效訊號分列。成功條件均值請搭配 n。'),
('執行環境','MATLAB 與 Humble Nav2 插件。合成地圖與差速運動學，外框及加速度為假設。'),
('判讀','P5_MPPI 含 P5 首顆種子。P9 統計包含搜尋歷程。原工作表保留規劃時文字。'),
('資料位置',str(src)+' 與 results/<run_id>/，成對差為前者減後者。')]
sheet('18_結果入口',[dict(項目=a,說明=b) for a,b in notes])
book.active=17;book.worksheets[17].column_dimensions['B'].width=105
for i,k in enumerate(['inventory','counts_and_means','paired','eq24','eq24_segments','optimization_summary','sensitivity','pareto','validation','selection','holdout_by_map','failures'],19):
    sheet(str(i)+'_'+k,read(k))
sheet('31_底盤',list(csv.DictReader(open('reports/vehicle_parameters.csv'))))
book.save(out/'AMR_results.xlsx')
assert xl.load_workbook(out/'AMR_results.xlsx',read_only=True).worksheets[17].title=='18_結果入口'
plt.rcParams.update({'font.family':FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc').get_name(),'axes.unicode_minus':False})
intro=[label,f'共 {n:,} 筆排程，含離線規劃、未執行及失敗項目。閉迴路共 {ticks:,} 個時間點。',
'P2 的 90 條正常規劃中有 88 條成功。G6 失敗兩條。六組均拒絕狹門負對照。',
'V3 相對 V0 平均執行淨空增加 6.97 cm，五圖配對區間為 −0.74 至 14.75 cm。',
'P4 原生 RPP 下，S0、S1 各成功 58/60。S2 與 S3 分別為 27/60、30/60。',
'加保守檢查後兩者各為 58/60，其中 42 與 41 次回退，不能歸功於平滑本身。',
'P6 嚴格原式缺少 ω_N。明設為零後成功 0/15，修正模型兩種權重各 15/15。',
'P7 擾動測試 2,465/2,562 抵達，2,328 次同時符合完整限制。',
'P8 橫穿場景主動禮讓由 58/270 增至 270/270。群體場景由 0/270 增至 120/270。',
'有效門訊號 270/270 抵達。過期及逾時訊號共 18 次，均停等至逾時。',
'使用合成地圖。外框 0.8 × 0.6 m、輪軸置中與加速度均為 ASSUMED。',
'本機 Nav2 插件在程序內呼叫。時間不含 DDS、實車與感測器硬體。']
if read('eq24_segments'):intro.insert(7,'Eq.24 權重 0.8 時，改用連線投影影響 7/15 條路徑，三個可執行模型的成功數一致。')
with PdfPages(out/'AMR_report.pdf') as pdf:
    fig=plt.figure(figsize=(11.7,8.3))
    fig.text(.07,.9,'AMR 導航實驗  /  結果摘要',fontsize=24,color='#12475A')
    for i,s in enumerate(intro):fig.text(.07,.81-.056*i,s,fontsize=12,color='#184454')
    pdf.savefig(fig);plt.close(fig)
    for stage in dict.fromkeys(r['stage'] for r in counts):
        rows=[r for r in counts if r['stage']==stage and r['n']!='0']
        for j in range(0,len(rows),22):
            part=rows[j:j+22];fig,ax=plt.subplots(figsize=(11.7,8.3));fig.subplots_adjust(left=.29,right=.88,top=.85,bottom=.15)
            for i,r in enumerate(part):
                v=float(r['success_rate']);ax.barh(i,v,color='#148681',height=.62)
                ax.plot([float(r['wilson_low']),float(r['wilson_high'])],[i,i],color='#183A52',lw=2)
                ax.text(1.02,i,r['successes']+'/'+r['n'],va='center')
            ax.set_yticks(range(len(part)),[r['arm'] for r in part]);ax.invert_yaxis();ax.set_xlim(0,1)
            ax.set_xlabel('成功比例與 Wilson 95% 區間');ax.spines[['right','top']].set_visible(False)
            fig.text(.07,.92,stage+'   /   '+part[0]['level'],size=18,color='#12475A')
            fig.text(.07,.045,'成功數含採用回退後抵達的任務。負對照預期拒絕通行。相同地圖上的觀察有相關性，跨圖推論請參照 paired.csv。',size=10)
            pdf.savefig(fig);plt.close(fig)
def save(name,lines):
    """Write a new Chinese UTF-8 Markdown appendix."""
    (out/name).write_text('\n\n'.join(lines)+'\n')
save('summary.md',['# 導航驗證']+intro+['## 保留集抵達與完整可行數']+[f"{r['arm']}  抵達 {r['successes']}/{r['n']}，完整可行 {r['feasible'] or '無執行'}" for r in read('holdout_by_map')])
save('failure_analysis.md',['# 失敗與排除','保留所有失敗。P6 嚴格公式未定義，P8 過期與逾時為預期安全停止。P9 候選可有多條任務，以下為任務次數。']+[r['stage']+'  '+r['failures'] for r in inv]+['逐組原因見 '+str(src/'failures.csv')])
save('reproducibility_manifest.md',['# 可重現性',label,'詳見 ../implementation_notes.md、../experiment_protocol.md、../vehicle_parameters.csv。版本清單見工作區 audit/dependency_manifest.txt。','每筆 run_id 對應 results 下同名目錄。各批次 _sources 保留執行版本。控制時間序列見 ticks.csv.gz。']+[str(p)+'  '+hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(src.glob('*.csv'))+sorted(Path('results').glob('*/_sources/sha256.json'))+list(Path('results').glob('freeze.json'))])
print(label,n,ticks,out)
