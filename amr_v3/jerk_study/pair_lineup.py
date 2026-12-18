from pathlib import Path
code=Path('pair_arch.py').read_text().replace('G11J_G13_architecture.xlsx','G11J_G13_lineup.xlsx')
exec(code[:code.index("a=page('歷代比較'")])
hy='Hybrid A* + Voronoi'
sm='Smac Hybrid A*'
mix='RPP → PID + MPC'
pid='PID + MPC'
alg=[
('NavFn','DWB','以候選速度軌跡評分，作為基準'),
('網格 A*','RPP','依曲率與障礙距離調整追蹤速度'),
('網格 A*','DWB','與 G2 比較局部控制，僅供診斷'),
('網格 A*','MPPI','採樣未來控制序列'),
('Smac 2D','RPP','以 Smac 二維網格搜尋'),
(sm,'RPP','以 Dubins 運動模型搜尋'),
('Voronoi A*（論文）',pid,'論文網格規劃搭配修正版控制'),
(hy,'RPP','以距離場和骨架引導全域搜尋'),
(hy,'MPPI','與 G8 共用規劃架構，改用採樣控制'),
(hy,pid,'直接追蹤參考路徑，不經 RPP'),
(hy,mix,'由 RPP 提供參考速度與轉向'),
(hy,pid,'衝突時可產生 8 條五次多項式繞行候選'),
(sm,'RPP','G6 加入致動器限制補償'),
(hy,mix,'G11 調參並加入致動器限制補償'),
(sm,'RPP','狀態估測、Jerk 限制、精準停靠'),
(hy,'RPP','狀態估測、Jerk 限制、精準停靠'),
(hy,'RPP','沿用 G11-J 路徑及平順控制，移除 PID、MPC'),
(hy,mix,'沿用 G11-J 平順控制，改回共用停靠'),
(hy,mix,'實車基準｜估測、Jerk 限制、精準停靠，遇阻等待'),
(hy,mix,'實車候選｜沿用 G11-J，增加迎面預判與主動繞行')]
a=sheet('歷代比較','H3–H5    /    20 組演算法搭配與靜態成績     •     藍色 G11-J、綠色 G13 為實車驗證組','每組 291 趟，均含 S1 平滑。先看合格率，再看合格趟平均。G7 無合格趟故留白。動態功能列於設計欄，其效益請看「改良成效」。',[16,24,22,46,9,11,12,13,11,13,11])
a.set_paper(8);a.fit_to_pages(1,1);a.set_zoom(80)
a.activate()
order=[18,19]+list(range(18))
names2={'G11J':'G11-J','G6plus':'G6+','G11plus':'G11+','G6J':'G6-J','G8J':'G8-J'}
def show(n):return names2.get(n,n)
table(a,['組別','全域路徑規劃','局部控制','主要設計與比較目的','合格趟','合格率','偏移 cm','線 Jerk m/s³','導航 s','運算 ms','成本 J'],[],[])
for i,k in enumerate(order,3):
 rowdata=[show(old[k][0]),*alg[k],*old[k][1:]]
 a.set_row(i,32 if i<5 else 25)
 for c,v in enumerate(rowdata):
  bg=([blue,green][i-3] if c==0 else ['#DCEBFF','#CFF4E9'][i-3]) if i<5 else ['#F1F5FA','#FFFFFF'][i%2]
  f=fmt(bg_color=bg,font_color='white' if i<5 and c==0 else navy,bold=i<5 or c==0,align='left' if c in [1,2,3] else 'center',text_wrap=True,num_format='0.0%' if c==5 else '0.0000' if c>=6 else 'General')
  a.write(i,c,v,f)
a.autofilter(2,0,22,10);a.freeze_panes(3,1)
for i,t in enumerate(['RPP 為調速純追蹤。RPP → PID + MPC 表示 RPP 先提供參考，PID 控制線速度，MPC 預測並控制轉向。G11-J 與 G13 共用這套循跡控制。','DWB 對候選速度軌跡評分，MPPI 以採樣方式最佳化控制序列。Jerk 限制器用來平順加減速，與最右側的任務綜合成本 J 不同。','代碼對照：G11J = G11-J，G6J = G6-J，G8J = G8-J，plus = +。G8matched 用來檢驗 PID 與 MPC 的貢獻，G11shared 用來檢驗精準停靠。'],24):
 a.merge_range(i,0,i,10,t,note);a.set_row(i,25)
exec(code[code.index('prev=[]'):])
