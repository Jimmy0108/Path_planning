from pathlib import Path
src=Path('pair_summary.py').read_text().splitlines()
exec(src[1].replace('G11J_G13_summary.xlsx','G11J_G13_architecture.xlsx'))
def style(bg,fg=navy,bold=False,size=11):
 return w.add_format(dict(font_name='Microsoft JhengHei',font_size=size,font_color=fg,bg_color=bg,bold=bold,align='center',valign='vcenter',text_wrap=True))
common=style('#E4EEF8',navy,True);extra=style('#D4F3EB','#006655',True);wait=style('#FFF1D8','#854811',True)
arrow=style('#FFFFFF',blue,True,12);dark=style(navy,'white',True);basefmt=style(blue,'white',True);newfmt=style(green,'white',True)
plain=style('#F2F6FB',size=10);mint=style('#EDF9F5',size=10)
def page(n,t,sub):
 a=sheet(n,t,sub,[16]*10);a.set_paper(9);a.fit_to_pages(1,1);a.set_tab_color(green);return a
def box(i,l,r,text,f,h=32):
 a.merge_range(i,l,i,r,text,f);a.set_row(i,h)
def full(i,text,f=common,h=31):box(i,0,9,text,f,h)
def down(i):full(i,'↓',arrow,16)
a=page('兩組差異','G11-J   /   G13      兩組遇到同一位行人，會怎麼做？','兩組都會預測衝突。G11-J 在原路線上等待；G13 還能延後出發，或在確認有空間時產生繞行路徑。')
for l,r,t,f in [(0,1,'比較項目',dark),(2,5,'G11-J   ｜   原路等待',basefmt),(6,9,'G13   ｜   等待或主動繞行',newfmt)]:box(2,l,r,t,f,28)
for i,(label,left,right) in enumerate([
('共同全域規劃','Hybrid A* 結合 Voronoi 距離場與骨架，經 S1 平滑及路徑驗證。','沿用同一規劃器與平滑方法。兩組都以全域路徑作為循跡基準。'),
('衝突預測','以障礙物目前速度外推 2.6 秒，每 0.1 秒檢查一次預測間距。','保留相同的 2.6 秒檢查，另在出發前沿路徑檢查迎面衝突。'),
('出發前迎面來人','依一般衝突檢查決定是否等待。','按參考速度的 72%、86%、100% 推算到達時間。有迎面衝突就暫緩出發，0.4 秒後再查。'),
('有人停在路中','減速等待，待衝突解除後沿原路繼續。若一直被擋住，任務可能逾時。','最多評估 8 條五次多項式路徑。通過曲率及碰撞檢查才繞行，否則等待。'),
('路徑與控制','RPP 提供參考，PID 控制線速度，MPC 控制角速度。','沿用相同控制器追蹤選定路徑。每趟最多一次主動繞行，之後若再衝突就等待。'),
('靜態 H3–H5','291 / 291 合格，平均偏移 0.307 cm，線性 Jerk RMS 0.639 m/s³。','291 / 291 合格，偏移與 Jerk 相同。新增決策未改變這批靜態軌跡。'),
('多人交會','0 / 30 合格，30 趟均觸發監控停止。','30 / 30 合格。出發前等待也有貢獻，平均讓行約 37.55 秒。'),
('行人停留不走','0 / 30 合格，等待至逾時。','30 / 30 合格，30 趟均選定繞行。'),
('雙人穿越','完整干擾 27 / 30，僅致動延遲 30 / 30。','完整干擾 27 / 30，僅致動延遲 29 / 30。此情境未見合格率提升。'),
('驗證用途','先建立定位、輪速、循跡與停靠的實車基準。','再以相同路線驗證動態決策，量測感知延遲、等待時間及繞行代價。')],3):
 for l,r,t,f in [(0,1,label,common),(2,5,left,plain),(6,9,right,mint)]:box(i,l,r,t,f,42)
full(13,'判讀限制　｜　兩組比較可評估整套動態策略的效果。若要分辨延後出發與主動繞行各自的貢獻，還需分開驗證。',note,31)
for adv in [False,True]:
 g='G13' if adv else 'G11-J'
 a=page(g+' 架構圖',g+'     /     '+('預測迎面衝突，必要時改走局部路徑' if adv else '預測衝突，等待後沿原路續行'),'由上往下閱讀。藍色為共用模組，綠色為 G13 新增的決策，橘色為等待或停車。圖中狀態與障礙物來自模擬。')
 full(2,'全域規劃     ｜     地圖、起點與目標 → Hybrid A* + Voronoi → S1 平滑與驗證 → 全域參考路徑',dark)
 down(3)
 box(4,0,4,'車體狀態    /    延遲位姿、輪速與指令歷史 → 狀態估測',common)
 box(4,5,9,'環境狀態    /    局部成本地圖、障礙物位置與速度',common)
 down(5)
 if adv:
  box(6,0,6,'出發前檢查    /    三種車速情境是否預測到迎面衝突？',extra)
  box(6,7,9,'是 → 延後出發，0.4 秒後再查',wait)
  full(7,'↓   無衝突或已出發',arrow,19)
 else:
  full(6,'將估測車位投影至原路徑，取得目前進度與參考速度',common)
  down(7)
 full(8,'預測未來 2.6 秒    /    沿參考路徑推算車位，對障礙物做等速外推。每隔 0.1 秒檢查間距，是否有衝突？',dark)
 box(9,0,3,'↓   無衝突',arrow,18);box(9,4,9,'↓   有衝突',arrow,18)
 if adv:
  box(10,0,3,'繼續追蹤目前路徑',common,41);box(10,4,9,'尚未繞行且符合搜尋條件 → 生成最多 8 條五次多項式候選路徑，檢查曲率、車體掃掠與動態間距',extra,41)
  box(11,0,3,'↓   保留原路或已選路徑',common,40);box(11,4,6,'有可行解 ↓ 選最低成本路徑，繞行後接回全域線',extra,40);box(11,7,9,'無解或已繞行 → 等待，回到衝突檢查',wait,40)
 else:
  box(10,0,3,'保留原全域參考路徑',common,41);box(10,4,9,'減速等待，下一週期重新預測，期間不產生側向繞行路徑',wait,41)
  box(11,0,3,'↓   正常循跡',common,40);box(11,4,9,'衝突解除 → 回到原路循跡。持續阻塞 → 等待至任務逾時。',wait,40)
 full(12,'↓   可行駛時進入控制器。等待與保護制動優先，直接執行停車指令。',arrow,22)
 box(13,0,6,'循跡    /    RPP 提供參考 → 縱向 PID ＋ 轉向 MPC → 線速度 v 與角速度 ω',common)
 box(13,7,9,'近終點    /    切換精準停靠控制',common)
 down(14)
 full(15,'正常循跡與停靠    /    Jerk Governor 限制加速度變化 → 致動器補償 → 輪速及加速度限制',common)
 down(16)
 full(17,'差速逆運動學 → 左右輪速度 → 模擬打滑與正運動學 → 掃掠碰撞監控及位姿更新',dark)
 full(18,'回授    /    每 50 ms 更新一次車體與環境狀態。到達目標並停妥後結束；監控介入時執行保護制動。',note,29)
 full(19,'案例    /    '+('行人停在路中時 30/30 通過。128 次選定繞行的完整週期平均 6.48 ms，包含路徑生成、控制與安全檢查。' if adv else '行人停在路中時 30/30 逾時。行人停止 3 秒或 5 秒再走時，兩種情境各有 29/30 趟合格。'),note,29)
a=page('效果與代價','行人停在路中央，車子還能完成任務嗎？     /     M6  同場景比較','行人於第 5 秒停在道路中央。下圖選用相同種子 9101，紅色為停留位置，黃點為起點，紫點為實際停止位置。灰線為原參考路徑。')
a.activate()
for b,g in enumerate(G):
 x=runs[6,g][0];assert x[0]==9101
 im=Image.open(picture(x)).convert('RGB')
 p=ImageDraw.Draw(im);sc=59
 def marker(y,color):
  u=500+.09208533349*sc;v=310+(5-y)*sc
  p.ellipse([u-16,v-16,u+16,v+16],fill=color)
 p.rectangle([485,410,527,508],fill='#F5F9FB')
 marker(5.025,'#DA3549')
 buf=io.BytesIO();im.save(buf,'PNG');buf.seek(0)
 box(2,b*5,b*5+4,['G11-J    /    等待至逾時     •     0 / 30 合格','G13    /    繞過行人並回到原路     •     30 / 30 合格'][b],newfmt if b else basefmt,25)
 a.insert_image(3,b*5,'example.png',{'image_data':buf,'x_scale':.465,'y_scale':.465,'x_offset':22,'y_offset':2})
 box(14,b*5,b*5+4,['本趟行駛 2.53 m，180 秒逾時，未到達目標','本趟行駛 10.28 m，24.75 秒抵達目標'][b],mint if b else plain,25)
for i,(h,t) in enumerate([
 ('完成更多任務','完整動態測試由 57/90 增至 87/90，多通過的 30 趟全部來自多人交會。雙人穿越與電梯門的合格數相同。'),
 ('維持靜態精度','靜態測試各 291/291 合格，平均循跡偏移同為 0.307 cm。這是模擬參考線偏移，不能直接當作實車定位精度。'),
 ('代價有多大？','行人停 5 秒再走時，29 對共同合格趟次中，G13 平均多走 0.89 m、少用 2.01 s。多人交會則平均讓行 37.55 s。'),
 ('何時仍有困難？','雙人穿越完整干擾測試中，G13 有 2 趟地面運動超限、1 趟監控停止。每趟最多主動繞行一次，仍需驗證連續阻塞。'),
 ('下一步建議','同步呈現最近人車間距、讓行時間與速度變化。以感測延遲、行人突然轉向及第二次阻塞測試，分開比較等待與繞行的效果。')],15):
 box(i,0,1,h,common,35);box(i,2,9,t,note,35)
def readcsv(p):
 return list(csv.DictReader(open(p,encoding='utf-8-sig')))
ss={r['variant']:r for r in readcsv('reports/Confirm/summary.csv') if r['phase']=='new_maps'}
raw=readcsv('reports/Confirm/runs.csv')
ref={(x['map_id'],x['seed']):x for x in raw if x['variant']=='G11J'}
keys='global_cm jerk_rms_mps3 navigation_time_s resource_ms J'.split()
old=[]
for g in ['G'+str(i) for i in range(1,13)]+['G6plus','G11plus','G6J','G8J','G8matched','G11shared','G11J','G13']:
 if g=='G13':
  u=avg(sum([runs[i,g] for i in range(3)],[]))
  old.append([g,291,1.,u[3],u[4],u[2],u[-2],u[-1]])
 else:
  z=ss[g];old.append([g,int(z['valid']),int(z['valid'])/291,*[float(z[k]) if z[k] else None for k in keys]])
a=page('歷代比較','H3–H5   /   同一批地圖與種子，20 組靜態結果','每組 291 趟。下表各組只對自身合格趟計算平均，合格數不同時請看「同種子改善」頁。G7 無合格趟，指標留白。G3 為診斷組。')
table(a,['組別','合格趟數','合格率','偏移 cm','線 Jerk m/s³','導航 s','運算 ms','J'],old,[2])
a.freeze_panes(3,1)
for i in [21,22]:
 for c,v in enumerate(old[i-3]):a.write(i,c,v,styles[1][2 if c==2 else 1 if type(v)==float else 0])
full(24,'靜態 J 最低為 G8J。G11J 與 G13 線性 Jerk 最低，G11shared 的平均偏移略低。G11J 即 G11-J，plus 代表 +。',note,32)
prev=[]
for g in ss:
 rr=[x for x in raw if x['variant']==g and x['feasible']=='True']
 if not rr or g=='G11J':continue
 prev.append([g,len(rr),*[float(1-sum(float(ref[x['map_id'],x['seed']][k]) for x in rr)/sum(float(x[k]) for x in rr)) for k in keys]])
prev.sort(key=lambda v:-v[1])
a=page('同種子改善','G11-J 相對各組改善幅度    /    正值表示降低，負值表示增加','各列只納入兩組均合格的同地圖、同種子紀錄。改善幅度 = 1 − G11-J 平均值 / 對照組平均值。G13 的靜態運動相同，計時與 J 另計。')
table(a,['對照組','配對數','偏移降低','Jerk 降低','導航時間降低','運算耗時降低','J 降低'],prev,[2,3,4,5,6])
a.conditional_format(3,2,2+len(prev),6,{'type':'cell','criteria':'<','value':0,'format':w.add_format({'font_color':'#AC3B18','bg_color':'#FFE9D9'})})
full(21,'相對 G6，G11-J 多通過 25 趟。在 266 對共同合格趟次，偏移降低 44.19%，Jerk 降低 64.83%，導航時間只縮短 0.30%。',note,30)
full(22,'相對 G8J，G11-J 偏移降低 46.92%，但累計運算多 19.32%，J 高 0.63%。差異來自整套配置，無法只歸因於參數調整。',note,30)
a=page('改良成效','改良成效    /    靜態循跡與動態任務分開判讀','左圖比較 G11-J 與各組在共同合格趟的結果。右圖為完整動態測試，每個情境 30 趟，僅列有相同測試紀錄的組別。')
ids=[next(i for i,x in enumerate(prev) if x[0]==g) for g in ['G6','G8','G11plus','G6J','G8J']]
plot(a.name,0,'G11-J 降低幅度（%）',[prev[i][0] for i in ids],[(t,'同種子改善',[(3+i,c,prev[i][c]) for i in ids]) for c,t in [(2,'偏移'),(3,'線性 Jerk')]],pc=True)
dyn={(r['variant'],r['phase']):int(r['valid']) for r in readcsv('final13/reports/summary.csv')}
dr=[[g,*[dyn[g,k] for k in K[3:6]]] for g in ['G6','G6plus','G11plus','G6J','G8J','G8matched','G11J','G12','G13']]
table(a,['組別','雙人穿越','多人交會','電梯門'],dr,start=15)
plot(a.name,1,'各情境合格趟數（最多 30）',[r[0] for r in dr],[(N[c+2],a.name,[(16+i,c,r[c]) for i,r in enumerate(dr)]) for c in [1,2,3]])
for i,t in enumerate(['多人交會','9 組中僅 G13 全部通過，其他 8 組均為 0/30。','等待與繞行','多人交會的成功包含出發前等待。不能把這項提升全歸功於繞行。','研究定位','G11-J 用於精準、平順循跡，G13 用於驗證動態決策。'],16):
 box(i,4,9,t,common if i%2==0 else note,30 if i%2 else 21)
exec('\n'.join(src[2:]))
