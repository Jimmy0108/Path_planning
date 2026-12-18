from pathlib import Path
exec(Path('pair_visual.py').read_text().rsplit('w.close()',1)[0].replace("Share/G11J_G13_visual.xlsx","Share/G11J_G13_summary.xlsx"))
a=sheet('核心結果摘要','核心結果摘要      /      G11-J   與   G13     •     雙輪差速 AMR 導航模擬','兩組靜態循跡表現相同。加入迎面等待與局部繞行後，G13 在完整動態測試多通過 30 趟，改善集中在多人交會。',[17]*10)
a.set_tab_color('#EF902A');a.fit_to_pages(1,1);a.set_paper(9)
def band(i,t):
 a.merge_range(i,0,i,9,t,title);a.set_row(i,23)
def row(i,vals,header=False):
 a.set_row(i,22)
 for j,(l,r) in enumerate([(0,1),(2,3),(4,5),(6,9)]):
  f=head if header else fmt(bg_color=['#F0F5FB','#E6F6F2'][i%2],font_color=[navy,blue,green,navy][j],bold=j in (1,2),align='center')
  a.merge_range(i,l,i,r,vals[j],f)
band(2,'01    任務合格率     /     主要測試集')
row(3,['測試集','G11-J','G13','差異與判讀'],True)
for j,txt in enumerate(['三張地圖均全數合格','增加 33.3 個百分點，雙人穿越仍各有 3 趟未通過','增加 35.6 個百分點，持續停留由 0/30 提升至 30/30']):
 u=rows[2*j:2*j+2]
 row(4+j,[u[0][0]]+[f'{round(q[2]*q[3])} / {q[2]}   ·   {q[3]:.1%}' for q in u]+[txt])
band(7,'02    靜態 H3–H5     /     每組 291 趟的平均表現')
for i,(lab,v,meaning) in enumerate([
 ('規劃長度／實走距離', [f'{avg(sum([runs[k,g] for k in range(3)],[]))[0]:.3f} / {rows[b][4]:.3f} m' for b,g in enumerate(G)],'平滑後的全域路徑與車體實際行駛距離'),
 ('導航時間',[f'{r[5]:.3f} s' for r in rows[:2]],'模擬車輛完成任務所需時間'),
 ('循跡偏移 RMSE',[f'{r[6]:.3f} cm' for r in rows[:2]],'相對全域參考線的均方根誤差'),
 ('線性 Jerk RMS',[f'{r[7]:.4f} m/s³' for r in rows[:2]],'加速度變化的均方根值'),
 ('綜合成本 J',[f'{r[8]:.5f}' for r in rows[:2]],'越低越好，兩組差異來自運算計時')],8):
 row(i,[lab,*v,meaning])
band(13,'03    運算耗時     /     控制頻率 20 Hz，每週期預算 50 ms')
for i,(lab,v,txt) in enumerate([
 ('全域搜尋平均',[f'{np.mean([glob[2*k+b][2] for k in range(6)]):.2f} ms' for b in range(2)],'六張地圖各取一筆，不含地圖前處理'),
 ('搜尋＋平滑＋驗證',[f'{np.mean([glob[2*k+b][5] for k in range(6)]):.2f} ms' for b in range(2)],'六張地圖等權平均，重複路線使用快取'),
 ('動態控制週期 P99',[f'{r[9]:.3f} ms' for r in rows[2:4]],'完整動態測試中，99% 的週期耗時不超過此值'),
 ('選定繞行的週期',['無主動繞行',f'平均 {er[6][3]:.2f} ms'],'128 次，最大 13.21 ms，含控制與安全檢查'),
 ('超過 50 ms 的週期',[f'{sum(r[-1] for r in loc[b::2])} / {sum(r[2] for r in loc[b::2]):,}' for b in range(2)],'全部 13 種情境，包含等待與未合格趟次')],14):
 row(i,[lab,*v,txt])
band(19,'04    實車驗證重點')
for i,t in enumerate(['先用 G11-J 核對底盤與循跡，再以 G13 驗證等待及繞行。停 5 秒再走的 29 對共同合格紀錄中，G13 平均多走 0.89 m，少用 2.01 s。','本頁為運動學模擬。主要測試集共 471 對，另有 33 對延遲與壓力測試。行人速度由模擬提供，實車感測、通訊與制動延遲仍待量測。'],20):
 a.merge_range(i,0,i,9,t,note);a.set_row(i,29)
w.close()
