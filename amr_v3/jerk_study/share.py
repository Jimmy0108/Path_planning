"""Self-contained charts and experiment records. Run from jerk_study. SI unless labelled."""
import sys,csv,json,math,os,re
from collections import Counter,defaultdict
from pathlib import Path
sys.path.insert(0,'excel_lib')
import xlsxwriter as xl
import numpy as np
from campaign import augment
from openpyxl import load_workbook
csv.field_size_limit(10**7)
preview='preview' in sys.argv
out=Path('reports')/('Preview' if preview else 'Share');out.mkdir(exist_ok=True)
f=json.load(open('results/freeze.json'))
roots={'原始研究':Path('..'),'控制延伸':Path('../local_study'),'平順控制':Path('.'),'動態規劃':Path('final13')}
def read(p):
    """Read CSV, preserving identifiers and unavailable fields."""
    with open(p,encoding='utf-8-sig') as stream:
        yield from csv.DictReader(stream)
def val(x):
    """Convert only explicit numbers and booleans."""
    if isinstance(x,(list,dict)):return json.dumps(x,ensure_ascii=False)
    if not isinstance(x,str):return x
    if x in ('True','False'):return x=='True'
    if x in ('','None','nan','NaN'):return None
    if len(x)<33 and re.fullmatch(r'[-+]?\d+(?:\.\d*)?(?:[eE][+-]?\d+)?',x):return float(x)
    return x
def start(name):
    """Create native Excel workbook with local data and cached formula values."""
    global b,header,number,pct,body,title,note,edit,accent
    b=xl.Workbook(str(out/(name+'.xlsx')),dict(constant_memory=name=="AMR_runs",strings_to_urls=False,strings_to_formulas=False,tmpdir=str(out)))
    def style(**kw):return b.add_format(dict(font_name='Microsoft JhengHei',font_size=10,valign='vcenter',**kw))
    header=style(bg_color='#15465B',font_color='white',bold=True)
    body=style(text_wrap=True);number=style(num_format='0.0000');pct=style(num_format='0.0%')
    title=b.add_format(dict(font_name='Microsoft JhengHei',bold=True,font_color='white',bg_color='#102F45',font_size=18,valign='vcenter'))
    note=style(font_color='#15465B',text_wrap=True,bg_color='#E5F3F2')
    edit=style(bg_color='#FFF1CD',text_wrap=True)
    accent=style(bg_color='#007D78',font_color='white',bold=True)
def page(name):
    """Prepare a print-friendly landscape sheet."""
    sh=b.add_worksheet(name);sh.hide_gridlines(2);sh.set_landscape();sh.set_paper(9);sh.fit_to_pages(1,0)
    sh.set_tab_color('#168782');sh.set_zoom(85);sh.set_default_row(19);return sh
def table(name,data,keys=None,widths=None):
    """Write a filterable Excel worksheet using the supplied column order."""
    if keys is None:
        data=list(data)
        if not data:return
        keys=list(dict.fromkeys(k for r in data for k in r))
    sh=page(name);sh.freeze_panes(1,2);sh.repeat_rows(0)
    sh.write_row(0,0,keys,header);sh.set_row(0,28);n=0
    for j,k in enumerate(keys):
        w=(widths or {}).get(k,52 if k in ['run_id','failures','reasons','parameters','說明','參數值'] else min(38,max(15,len(k)*1.45+3)))
        sh.set_column(j,j,w)
    for n,r in enumerate(data,1):
        for j,k in enumerate(keys):
            v=val(r.get(k))
            if v is None:continue
            assert not isinstance(v,str) or len(v)<32767,(name,k)
            sh.write(n,j,v,number if isinstance(v,float) and v!=int(v) else None)
    sh.autofilter(0,0,n,len(keys)-1)
    return sh
def batches():
    """Exclude symlink duplicates, retain integration tests and all unsuccessful cases."""
    for label,root in roots.items():
        for p in sorted((root/'results').glob('*/summary.csv')):
            if p.parent.is_symlink():continue
            yield label,p
def detailed():
    """All per-run metrics from each immutable batch; omit no columns."""
    start('AMR_runs')
    index=[]
    for label,root in roots.items():
        paths=[p for g,p in batches() if g==label]
        keys=['批次','原始檔案目錄']+list(dict.fromkeys(k for p in paths for k in next(read(p))))
        def records():
            for p in paths:
                n=0;tick=0;ok=0;invalid=0
                for r in read(p):
                    n+=1;tick+=int(float(r.get('ticks') or 0));ok+=r.get('success')=='True';invalid+=r.get('feasible')=='False'
                    yield dict(r,批次=p.parent.name,原始檔案目錄=str((p.parent.parent/r['run_id']).resolve().relative_to(Path('..').resolve())),)
                index.append(dict(資料來源=label,批次=p.parent.name,筆數=n,成功標記=ok,不可行標記=invalid,時間點=tick))
        table(label,records(),keys,{'原始檔案目錄':84})
    table('批次索引',index);b.close()
    with open(out/'inventory.csv','w',encoding='utf-8-sig') as h:
        w=csv.DictWriter(h,list(index[0]));w.writeheader();w.writerows(index)
    print('index',len(index),sum(r['筆數'] for r in index))
def ledger(folder):
    """Return derived metrics in cm, degrees and milliseconds."""
    for r in map(json.loads,open(Path(folder)/'ledger.jsonl')):yield augment(r)
names=['G'+str(i) for i in range(1,14)]+['G6plus','G11plus','G6J','G8J','G11J','G8matched','G11shared']
desc=['NavFn + DWB','A* + RPP','A* + DWB','A* + MPPI','Smac 2D + RPP','Smac Hybrid + RPP','Voronoi A* + PID/MPC','Hybrid A* + Voronoi + RPP','Hybrid A* + Voronoi + MPPI','Hybrid + Voronoi + PID/MPC','Hybrid + Voronoi + RPP + PID/MPC','G10 + 局部候選繞行','G11-J + 預測停讓及局部繞行','G6 + 致動限制','G11 調參 + 致動限制','G6 + 觀測補償與命令平順化','G8 + 觀測補償與命令平順化','G11 + 預測控制、平順化及精準停靠','G11-J 同路徑，移除 PID/MPC','G11-J 恢復共用停靠']
fields='J jerk_rms_mps3 angular_jerk_rms_radps3 global_cm position_cm yaw_deg navigation_time_s distance_m clearance_lower_m resource_ms yield_s callback_p95_ms'.split()
def group_rows(rows,key):
    """Per-group summaries, continuous statistics use feasible missions only."""
    groups=defaultdict(list)
    for r in rows:groups[key(r),r['variant']].append(r)
    for (sc,g),a in groups.items():
        v=[t for t in a if t['feasible']]
        yield dict(場景=sc,組別=g,總數=len(a),可行=len(v),可行率=len(v)/len(a),碰撞=sum(t.get('collision_count',0) for t in a),監督停車=sum(t.get('monitor_count',0) for t in a),繞行=sum(t.get('detours',0) for t in a),**{k:float(np.mean([r[k] for r in v])) if v else None for k in fields},failures=str(dict(Counter(t['infeasibility'] for t in a if not t['feasible']))),evidence='Proposed',level='Kinematic Simulation')
def chart(sh,sheet,cat,col,count,label,cell,percent=False):
    """Excel-native column chart with internal source references."""
    c=b.add_chart({'type':'column'})
    c.add_series(dict(name=label,categories=[sheet,1,cat,count,cat],values=[sheet,1,col,count,col],fill={'color':'#008981'},border={'none':True},points=[{'fill':{'color':'#E88942'}} if i==0 else {} for i in range(count)]))
    c.set_title({'name':label,'name_font':{'size':13}});c.set_legend({'none':True})
    c.set_y_axis({'min':0,'num_format':'0%' if percent else '0.00','major_gridlines':{'visible':True,'line':{'color':'#DFE8EB'}}})
    c.set_x_axis({'num_font':{'size':9,'rotation':-35}});c.set_size({'width':585,'height':295})
    sh.insert_chart(cell,c)
def main():
    """Construct presentation, diagnostics, provenance and field acceptance forms."""
    start('AMR_review')
    front=page('導航決策');front.set_column('A:P',11);front.fit_to_pages(1,1)
    raw=list(ledger('results/Precision')) if preview else list(ledger('results/Confirm'))+list(ledger('final13/results/G13Confirm'))
    if preview:raw=[r for r in raw if r['experiment']=='stress']
    dy=list(ledger('final13/results/Priority')) if preview else list(ledger('results/Dynamic'))+list(ledger('final13/results/G13Dynamic'))+list(ledger('final13/results/Pedestrian'))
    totals=sorted(group_rows(raw,lambda r:'開發雙圖' if preview else 'H3–H5'),key=lambda r:(-r['可行率'],r['J'] or 999))
    front.set_row(0,40);front.merge_range('A1:P1','AMR 導航研究    /    '+('開發資料預覽' if preview else '靜態追蹤與動態通行驗證'),title)
    for i,line in enumerate(['Proposed · Kinematic Simulation   ｜   20 Hz 差速底盤   ｜   合成地圖、模擬觀測與輪滑，實車規格尚待量測。',
        '先比完整可行率，再比共同可行樣本。以下圖表為各組可行任務均值，橘色標示按可行率、條件 J 排序的首組。無可行任務者為空白。',
        'G11-J 是靜態追蹤候選。G13 在相同控制器上加入預測停讓與繞行。靜態路徑相同，動態能力請看「動態通行」與「行人停留」。',
        'J 越低越好，含路長、時間、追蹤、線性 jerk 和運算。各項單位與驗收門檻請看「指標與限制」。原始逐趟指標另存 AMR_runs.xlsx。'],1):
        front.set_row(i,23);front.merge_range(i,0,i,15,line,note)
    if not preview:
        decision=page("選型建議");decision.set_column("A:A",26);decision.set_column("B:B",112);decision.fit_to_pages(1,1)
        decision.merge_range("A1:B1","實車驗證候選    /    如何讀這份報告",title);decision.set_row(0,42)
        for i,(h,v) in enumerate([
            ("證據範圍","Proposed / Kinematic Simulation。三張未參與調參的新合成圖，各 97 顆種子。硬體參數、行人偵測和煞停能力尚待實車驗證。"),
            ("先驗證 G11-J","三圖全數可行。相較 G8-J，291 對參考線偏移都較低，平均減少 0.271 cm，配對 95% 區間減少 0.266 至 0.277 cm。優先評估精準跟車和搬運。"),
            ("同步保留 G8-J","G8-J 每趟平均快約 1 秒，J 低約 0.00253，搭配簡單的 RPP。重視通行效率及運算成本時優先比較這組。"),
            ("G13 動態候選","持續停留、停 3 秒、停 5 秒各 30 趟，合計 90 趟均繞行可行。多人 30/30，平均等候 37.55 秒。主要靠先等候再出發，並未證明能穿越任意人群。"),
            ("必須改善","M6 全擾動橫穿 27/30。兩趟地面加速度超限，一趟監督停車。尚有突然移動、遮擋、多次改道及狹窄空間風險。"),
            ("下一步","先核對實車資料並量測響應，再做低速靜態路線，通過後以可控替身測試橫穿、停留和重新起步。請勿直接部署模擬增益。"),
            ("圖表操作","首頁以各組可行樣本為母體。使用逐圖比較的篩選器拆分場景。完整樣本數與失敗原因見綜合比較和未通過任務。"),
            ("版本","G11J、G8J、G6J 為平順控制版。G11plus、G6plus 是上一版。G13 沿用 G11J 凍結參數。舊資料及開發圖只用於回顧。")
        ],1):
            decision.set_row(i,56);decision.write(i,0,h,accent);decision.write(i,1,v,body)
        table('行人專項',read('final13/reports/pedestrian.csv'))
    t=table('綜合比較',totals);t.conditional_format(1,4,len(totals),4,{'type':'data_bar','bar_color':'#80D7CA'})
    for col,label,where in [(4,'完整可行率 ↑','A7'),(9,'線性 jerk RMS  (m/s³) ↓','I7'),(11,'參考路徑偏移  (cm) ↓','A23'),(8,'綜合成本 J ↓','I23')]:chart(front,'綜合比較',1,col,len(totals),label,where,col==4)
    front.print_area('A1:P39')
    table('逐圖比較',group_rows(raw,lambda r:r['map_id']))
    table('動態通行',group_rows(dy,lambda r:r['experiment']))
    table('行人停留',group_rows([r for r in dy if r['experiment'] in ('early','late','stay')],lambda r:r['experiment']))
    table('未通過任務',[{k:r.get(k) for k in 'run_id variant seed map_id infeasibility collision_count monitor_count terminal_error_m terminal_error_rad accel_peak_mps2 alpha_peak_radps2 clearance_lower_m'.split()} for r in raw+dy if not r['feasible']])
    table('組別搭配',[dict(組別=g,演算法=d,資格=f['qualification'].get(g,'沿用 G11J'),控制設定=json.dumps(f['selected'].get('G11J' if g=='G13' else g)[1])) for g,d in zip(names,desc)],widths={'演算法':60,'控制設定':90})
    table('凍結參數',[dict(組別=g,參數=k,參數值=v) for g,(base,a) in f['selected'].items() for k,v in a.items()])
    dyn=page('動態圖表');dyn.set_column('A:P',11);dyn.fit_to_pages(1,1)
    dyn.merge_range('A1:P1','動態避障    /    通行能力與等待代價',title);dyn.set_row(0,40)
    dyn.merge_range('A2:P2','每組使用相同行人軌跡與種子。無可行趟次時等待時間留白。橘色為第一欄，非名次。',note)
    scenarios=['cross','crowd','stay','early','late'] if preview else ['M6_full','Crowd_full','stay','early','late','Door_full']
    matrix=list(group_rows(dy,lambda r:r['experiment']))
    for j,sc in enumerate(scenarios):
        subset=sorted([r for r in matrix if r['場景']==sc],key=lambda r:(r['組別']!='G13',r['組別']))
        assert subset
        label={'cross':'行人橫穿','crowd':'多人','stay':'持續停留','early':'停留 3 秒','late':'停留 5 秒','Door_full':'門控','M6_full':'行人橫穿','Crowd_full':'多人'}[sc]
        sheet='圖源_'+sc
        table(sheet,subset).hide()
        chart(dyn,sheet,1,4,len(subset),label+' ｜ 完整可行率','A'+str(4+16*j),True)
        chart(dyn,sheet,1,18,len(subset),label+' ｜ 等待秒數','I'+str(4+16*j))
    dyn.print_area('A1:P'+str(4+16*len(scenarios)));dyn.set_h_pagebreaks([35,67])
    field_sheets()
    for name,p in [('參數來源','../reports/vehicle_parameters.csv'),('批次索引',out/'inventory.csv'),('初版總覽','../reports/tables/inventory.csv'),('原始組別與消融','../reports/tables/counts_and_means.csv'),('初版最佳化','../reports/tables/optimization_summary.csv'),('初版敏感度','../reports/tables/sensitivity.csv'),('初版選解','../reports/tables/selection.csv'),('方程24','../reports/tables/eq24.csv'),('原始留出集','../reports/tables/holdout_by_map.csv'),('局部開發','../local_study/reports/final/summary.csv'),('守門模型','../local_study/reports/model11/results.csv'),('停靠複核','reports/Precision/summary.csv'),('ZMP估算','reports/Precision/zmp_means.csv'),('新敏感度','results/P9_Sobol/sensitivity.csv'),('新選解','results/P9_Validation/candidates.csv')]:
        if Path(p).exists():table(name,read(p))
    if not preview:
        for prefix in ['Confirm','Dynamic']:
            for tab in ['paired','stats']:table(prefix+'_'+tab,read('reports/'+prefix+'/'+tab+'.csv'))
        table('G13配對',read('final13/reports/paired.csv'))
    b.close()
    w=load_workbook(out/'AMR_review.xlsx')
    assert len(w.worksheets[0]._charts)==4
    print('sheets',len(w.sheetnames))

def field_sheets():
    """Blank measurement fields. No inferred vehicle acceptance."""
    sh=page('指標與限制');sh.set_column('A:A',28);sh.set_column('B:B',110)
    for i,(k,v) in enumerate([
        ('判讀','所有新結果屬 Proposed / Kinematic Simulation。初版另含 Offline、Reproduced。真實硬體尚未驗證。'),
        ('可行率','全體任務為分母，規劃失敗、監督停車、碰撞、超時、終點超差、驅動與地面越界都算失敗。空白表示無可用數據。'),
        ('配對差','Confirm、Dynamic 的 paired 為 G11J 減對照。G13配對為 G13 減對照。同一圖、種子，連續值限雙方可行。區間按配對種子重抽。'),
        ('J 成本','0.20×路長/25 + 0.20×時間/80 + 0.25×偏移/0.1 + 0.10×線性 jerk/8 + 0.05×規劃毫秒/100 + 0.20×資源毫秒/2000。路長、偏移以 m 計。'),
        ('單位','global_cm 是對平滑全域參考線的 RMSE。position_cm 與 yaw_deg 為終點誤差。jerk 單位 m/s³、rad/s³。clearance_lower_m 為足跡掃掠淨空保守下界。'),
        ('時序','resource_ms 為規劃、平滑及累計 callback 耗時。20 Hz，50 ms 超期比率 ≤1%。規劃按設定與路線快取，重複種子不是獨立規劃計時。'),
        ('場景','H3 直角走廊、H4 柱陣、H5 長迴廊。M6 橫穿、Crowd 多人、Door 門控。stay 停在中央，early 停 3 秒，late 停 5 秒。'),
        ('動態解讀','繞行會增加對原路線的偏差。應搭配通行率、等待、淨空和時間判讀。門控故障預期拒絕通行。停車後的行人行為未持續模擬。'),
        ('資料邊界','新留出集為每圖 97 顆配對種子。G3 驗證未全通過，僅供診斷。G6plus、G11plus 為上一輪對照。新舊批次不得直接相加作成功率。'),
        ('ZMP','離線初估，假設重心在車軸中心正上方、等高平地、忽略側傾俯仰力矩。偏移除以高度約為 −(dv/dt, vω)/g。尚未量測支撐多邊形。'),
        ('原始資料','AMR_runs 工作簿列出批次與原始目錄，相對於 amr_v3。每趟使用 run_config.json、metrics.json，模擬時間序列另見 ticks.csv.gz。'),
        ('例外紀錄','P9 Sobol 的 G12_0078_M2_1 在優先跑 G13 時曾暫停，牆鐘耗時含約 78 s 等候。該次 callback 無超期，保留原紀錄。')]):
        sh.set_row(i,40);sh.write(i,0,k,accent);sh.write(i,1,v,body)
    sh=page('實車核對');sh.set_column('A:A',28);sh.set_column('B:D',23);sh.set_column('E:E',68)
    sh.write_row(0,0,['實車上線前量測','來源','模擬值','實測值','核對項目'],header)
    for i,(k,src,v,n) in enumerate([
        ('輪半徑 m','使用者',.08,'空載及滿載有效滾動半徑'),('輪距 m','使用者',.47697,'核對有效輪距與轉向符號'),('最大速度 m/s','使用者',.8,'規格上限，測試速度另行核定'),('地圖解析度 m','使用者',.05,'核對地圖尺度、座標、原點'),('長度 m','假設',.8,'含外凸件、貨物'),('寬度 m','假設',.6,'含安全防護件'),('軸中心偏移 m','假設',0,'量測相對 base_link 位置'),('角速率 rad/s','假設',1.2,'確認控制器限幅'),('線加速度 m/s²','假設',.8,'另量煞停距離與減速度'),('角加速度 rad/s²','假設',2.4,'原地及移動測試'),('輪速 rad/s','假設',10,'編碼器換算、減速比'),('輪加速度 rad/s²','假設',10,'實際驅動限制'),('響應時間 s','假設',.2,'階躍響應辨識'),('掃掠淨空 m','模擬門檻',.1,'不是實車保護區設定，須由現場風險評估決定'),('感測延遲 s','假設',.1,'量測時間同步、最差延遲與掉幀'),('重心與支撐輪座標','待測','','空載及滿載，先確認支撐多邊形'),('安全鏈與急停','待核對','','獨立確認急停、防護停車、通訊中斷與復歸功能')],1):
        sh.write_row(i,0,[k,src,v]);sh.write_blank(i,3,None,edit);sh.write(i,4,n)
    sh=page('實車驗收');sh.set_column('A:T',16);sh.set_column('B:B',34);sh.freeze_panes(2,2)
    sh.merge_range('A1:T1','實車量測空表  ｜  先確認底盤、安全鏈與現場核定限制。封閉場地低速起步，用替身障礙測試。公式僅對照模擬門檻，不代表實車安全核准。',note)
    sh.set_row(0,35)
    sh.write_row(1,0,['日期','場景','組別','設定版本','載重 kg','速度 m/s','時間 s','距離 m','偏移 cm','線 jerk RMS','角 jerk RMS','終點 cm','終點 °','淨空 m','碰撞次數','監督停車次數','超期比例 0–1','已停穩','部分門檻比對','備註'],header)
    for i in range(2,102):
        n=i+1
        for j in range(20):sh.write_blank(i,j,None,edit)
        if i<10:sh.write(i,1,['直線','直角轉彎','窄通道','精準停靠','固定障礙','移動替身橫穿','替身停留與再起步','感測中斷保護'][i-2])
        sh.write_formula(i,18,f'=IF(OR(COUNT(L{n}:Q{n})<6,R{n}=""),"待量測",IF(AND(L{n}>=0,L{n}<=5,ABS(M{n})<=2,N{n}>=0.1,O{n}=0,P{n}=0,Q{n}>=0,Q{n}<=0.01,R{n}="是"),"符合部分門檻","需檢查"))',None,'待量測')
    sh.data_validation('R3:R102',{'validate':'list','source':['是','否']})
    sh.data_validation('C3:C102',{'validate':'list','source':names})
if __name__=='__main__':
    if 'detail' in sys.argv:detailed()
    if 'main' in sys.argv:main()
