import csv,gzip,sys,json,io,math,collections as co,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
sys.path.insert(0,'excel_lib')
import xlsxwriter as xl
G=['G11-J','G13']
K='H3 H4 H5 M6_full Crowd_full Door_full stay early late M6_lag blocked_lane door_stale door_timeout'.split()
N='走廊H3 柱列H4 螺旋H5 雙人穿越 多人交會 電梯門 持續停留 停3秒 停5秒 僅致動延遲 固定阻塞 過期訊號 門未開'.split()
desc=['沿直角走廊轉向','繞過多排柱體','長距離連續轉彎','M6 兩人由相反方向橫穿，完整干擾','四人沿上下通道移動，注意讓行時間','門開後等待有效訊號再通過','行人第 5 秒停在路中，不再移動','第 5 秒停下，第 8 秒再走','第 5 秒停下，第 10 秒再走','M6 雙人穿越，僅模擬致動器延遲','路中央固定障礙物，單次探測','門訊號失效，預期等待至逾時','門持續關閉，預期等待至逾時']
runs=co.defaultdict(list); ticks=co.defaultdict(list);ev=co.defaultdict(list)
for stage in ['Confirm','Dynamic','G13Confirm','G13Dynamic','Pedestrian']:
 root=Path('results' if stage in ('Confirm','Dynamic') else 'final13/results')
 for r in csv.DictReader(open(root/stage/'summary.csv',encoding='utf-8-sig')):
  g=r['run_id'].split('_')[-1].replace('G11J','G11-J')
  if g not in G:continue
  k=r['map_id'] if 'Confirm' in stage else r['experiment'];d=root/r['run_id'];i=K.index(k)
  events={round(o['t_s'],3):o['state'] for o in json.load(open(d/'events.json')) if o['state'] in ('CHECK','DETOUR','HOLD_ONCOMING')}
  v=[]
  with gzip.open(d/'ticks.csv.gz') as f:
   ix=next(f).strip().split(b',').index(b'callback_ms')
   for line in f:
    x=line.split(b',',ix+1);v.append(float(x[ix]))
    if events and (st:=events.get(round(float(x[0]),3))):ev[st,i].append(v[-1])
  ticks[i,g].extend(v)
  def val(s):return [float(r[x]) for x in s.split()]
  p,s,b,l,t,e,j,c=val('planning_ms smooth_ms validation_ms length_m elapsed_s cte_rmse_m jerk_rms_mps3 callback_mean_ms')
  ok=r['feasible']=='True';res=p+s+c*len(v)
  J=.2*l/25+.2*t/80+.25*e/.1+.1*j/8+.05*p/100+.2*res/2000 if ok else None
  z=[l,float(r['distance_m']),float(r['navigation_time_s']) if ok else None,e*100,j,*val('angular_jerk_rms_radps3'),100*float(r['terminal_error_m']),math.degrees(float(r['terminal_error_rad'])),*val('clearance_lower_m yield_s door_wait_s'),res,J]
  runs[i,g].append((int(r['seed']),ok,z,[p,s,b,p+s+b,*val('edt_ms skeleton_ms')],d,r,v))
for a in runs.values():a.sort()
assert sum(map(len,runs.values()))==1008 and sum(map(len,ticks.values()))==1006162
for i in range(13):assert [x[0] for x in runs[i,G[0]]]==[x[0] for x in runs[i,G[1]]]
w=xl.Workbook('reports/Share/G11J_G13_visual.xlsx')
navy='#12314B';blue='#2763AF';green='#008579'
def fmt(**kw):return w.add_format(dict(font_name='Microsoft JhengHei',font_size=10,valign='vcenter',**kw))
title=fmt(bold=True,bg_color=navy,font_color='white',indent=1)
head=fmt(bold=True,bg_color=green,font_color='white',text_wrap=True,align='center')
note=fmt(bg_color='#E7F2F6',font_color=navy,text_wrap=True,indent=1)
styles=[[fmt(bg_color=bg,num_format=f,font_color=navy) for f in ['General','0.0000','0.0%']] for bg in ['#F0F5FB','#E6F6F2']]
def sheet(n,t,sub,cols):
 a=w.add_worksheet(n);a.hide_gridlines(2);a.set_landscape();a.fit_to_pages(1,0);a.set_zoom(85);a.set_default_row(20);a.set_tab_color(green);a.set_margins(.25,.25,.4,.4)
 for j,c in enumerate(cols):a.set_column(j,j,c)
 for i,(s,h,f) in enumerate([(t,30,title),(sub,34,note)]):a.merge_range(i,0,i,min(9,len(cols)-1),s,f);a.set_row(i,h)
 return a
def table(a,labels,rows,pct=[],start=2):
 a.write_row(start,0,labels,head);a.set_row(start,36)
 for i,row in enumerate(rows,start+1):
  for j,v in enumerate(row):a.write(i,j,v,styles[i%2][2 if j in pct else 1 if type(v)==float else 0])
 if start==2:a.freeze_panes(3,2)
def avg(rr):
 z=[x[2] for x in rr if x[1]]
 return list(map(float,np.mean(z,axis=0))) if z else [None]*13
def timings(v):return [len(v),*map(float,[np.mean(v),*np.percentile(v,[50,95,99,100])]),sum(t>50 for t in v)]
def pair(i):return [runs[i,g] for g in G]
dash=sheet('總覽','AMR    /    G11-J × G13     •     雙輪差速導航模擬','6 張地圖   /   13 種情境   /   504 對相同種子   /   1,006,162 個控制週期。先看合格率，再比較合格趟成本。下方圖表可在 Excel 編輯。',[16]*10)
rows=[]
for lab,ids in [('靜態 H3–H5',range(3)),('完整動態',range(3,6)),('停留與再走',range(6,9))]:
 for g in G:
  rr=sum([runs[i,g] for i in ids],[]);u=avg(rr);v=sum([ticks[i,g] for i in ids],[])
  rows.append([lab,g,len(rr),sum(x[1] for x in rr)/len(rr),*u[1:5],u[-1],float(np.percentile(v,99))])
table(dash,['測試集','組別','趟數','合格率','實走 m','導航 s','偏移 cm','Jerk m/s³','平均 J','週期 P99 ms'],rows,[3])
for i,s in enumerate(['靜態兩組各 291/291 合格，路徑與行駛表現相同。G13 新增迎面衝突等待與最多一次主動繞行。','多人交會與持續停留各 30 趟，G13 都全數合格，G11-J 都未通過。兩組完整干擾雙人穿越均為 27/30。','導航、誤差與 J 按各組合格趟平均，成功樣本不同時不可直接推論速度優劣。週期統計包含失敗、等待及停止。','圖表空白表示無合格樣本。地圖頁展示同一種子的兩條實際軌跡，詳細數值見情境比較、配對差值與逐趟紀錄。']):
 dash.merge_range(9+i,0,9+i,9,s,note);dash.set_row(9+i,23)
labels='規劃長 m|實走 m|導航 s|偏移 cm|線 Jerk m/s³|角 Jerk rad/s³|終點 cm|航向 °|靜態淨空 m|讓行 s|等門 s|累計運算 ms|綜合 J'.split('|')
summ=[];glob=[];loc=[];details=[];delta=[];charts=[]
for i,n in enumerate(N):
 A,B=pair(i);both=[(x,y) for x,y in zip(A,B) if x[1] and y[1]]
 delta.append([n,len(A),len(both),*[float(np.mean([y[2][j]-x[2][j] for x,y in both])) if both else None for j in range(13)]])
 for g,rr in zip(G,[A,B]):
  ok=sum(x[1] for x in rr);c=co.Counter(x[5]['infeasibility'] for x in rr if not x[1])
  summ.append([n,g,len(rr),ok,ok/len(rr),sum(int(x[5]['collision_count']) for x in rr),sum(int(x[5]['detours'] or 0) for x in rr),*avg(rr),str(dict(c)) if c else '—'])
  glob.append([n,g,*rr[0][3],len(set(x[3][0] for x in rr))]);loc.append([n,g,*timings(ticks[i,g])])
  for seed,ok,z,h,d,r,v in rr:
   details.append([n,g,seed,int(ok),r['infeasibility'],float(r['elapsed_s']),*z,*h,*timings(v),int(r['collision_count']),int(r['monitor_count']),int(r['detours'] or 0),str(d)])
 charts.append([n,*[row[j] for row,j in []]])
def grid(name,sub,cols,rows,pct=[]):
 a=sheet(name,'G11-J    /    G13      •      '+name,sub,[18,15]+[15]*(len(cols)-2));table(a,cols,rows,pct,16);a.autofilter(16,0,len(rows)+16,len(cols)-1);a.freeze_panes(2,0);a.repeat_rows(16,16);return a
base=['情境','組別'];tm=['週期數','平均 ms','P50 ms','P95 ms','P99 ms','最大 ms','超過 50 ms'];gh=['搜尋 ms','平滑 ms','驗證 ms','三項合計 ms','EDT ms','骨架 ms']
grid('情境比較','以全數試驗計合格率與事件數，其餘為合格趟平均。兩種門異常屬預期安全等待，不計入總覽。',base+['總趟','合格','合格率','碰撞次數','繞行次數']+labels+['不合格原因及次數'],summ,[4]).set_column(20,20,55)
grid('配對差值','G13 減 G11-J，只比較同一情境、同一種子且雙方均合格的趟次。負值代表 G13 較小，淨空則越大越好。',['情境','總對數','可比對數']+labels,delta)
grid('全域計時','各情境以首個種子的紀錄展示。相同規劃設定有快取，不能當成多次獨立測速。EDT 與骨架是地圖前處理，未計入三項合計。',base+gh+['搜尋時間相異值數'],glob)
grid('控制週期','逐週期統計完整模擬 callback，含狀態估測、控制、安全檢查和等待。20 Hz 每週期預算 50 ms。',base+tm,loc)
er=[]
for st,lab in [('DETOUR','選定繞行'),('CHECK','未選出路徑'),('HOLD_ONCOMING','迎面等待')]:
 for i in range(13):
  if ev[st,i]:er.append([N[i],lab,*timings(ev[st,i])])
 er.append(['全部情境',lab,*timings(sum([ev[st,i] for i in range(13)],[]))])
grid('繞行計時','僅 G13。按事件與 tick 時間配對，選定繞行包含同週期的候選檢查。數字含後續控制與安全運算，無單獨函式計時。',['情境','事件']+tm,er)
grid('逐趟紀錄','1 代表合格。失敗趟保留截止時的實走與誤差，導航完成時間及 J 留白。原始資料夾相對於 jerk_study。',base+['種子','合格','不合格原因','經過 s']+labels+gh+tm+['碰撞','監控停止','繞行','原始資料夾'],details).set_column(4,4,32)
metrics=[('合格率',summ,4),('全域搜尋 ms',glob,2),('規劃路徑 m',summ,7),('實際行駛 m',summ,8),('導航時間 s',summ,9),('控制週期 P99 ms',loc,6),('線性 Jerk RMS  m/s³',summ,11),('全域偏移 RMSE  cm',summ,10)]
source=grid('圖表數據','總覽圖表來源，僅列主要九種情境。空白表示無合格樣本。',['情境']+[m+' '+g for m,_,_ in metrics for g in G],[[N[i]]+[a[i*2+b][j] for m,a,j in metrics for b in range(2)] for i in range(9)],[1,2])
for k,(m,_,_) in enumerate(metrics):
 ch=w.add_chart({'type':'bar'})
 for b,g in enumerate(G):
  ch.add_series({'name':g,'categories':['圖表數據',17,0,25,0],'values':['圖表數據',17,1+k*2+b,25,1+k*2+b],'fill':{'color':[blue,green][b]},'border':{'none':True},'gap':55})
 ch.set_title({'name':m,'name_font':{'size':12}});ch.set_legend({'position':'bottom'});ch.set_size({'width':530,'height':328});ch.set_y_axis({'reverse':True,'num_font':{'size':9}});ch.set_x_axis({'min':0,**({'max':1,'num_format':'0%'} if not k else {})})
 dash.insert_chart(14+13*(k//2),5*(k%2),ch)
dash.set_paper(8);dash.fit_to_pages(1,2);dash.set_h_pagebreaks([40])
def picture(x):
 d=x[4];root=ET.parse(d/'route.svg').getroot();W,H=map(float,root.get('viewBox').split()[2:])
 im=Image.new('RGB',(1000,620),'#F5F9FB');p=ImageDraw.Draw(im);sc=min(970/W,590/H)
 def pt(x,y):return (500+(x-W/2)*sc,310+(H/2-y)*sc)
 def rect(x,y,w,h,c):p.rectangle([pt(x,y+h),pt(x+w,y)],fill=c)
 def dot(x,y,r,c):
  u,v=pt(x,y);p.ellipse((u-r,v-r,u+r,v+r),fill=c)
 for a in root[1]:
  if a.tag.endswith('rect'):rect(*[float(a.get(k)) for k in ('x','y','width','height')],navy)
 o=next((u['truth'] for u in json.load(open(d/'run_config.json')).values() if isinstance(u,dict) and 'truth' in u),{})
 for a,b,r,v,u in o.get('tracks_m_m_radius_vx_vy',[]):
  dot(a,b,r*sc,'#E96354');p.line([pt(a,b),pt(a+v*2,b+u*2)],fill='#E96354',width=5)
 if o.get('door_rect_m'):rect(7.4,4.1,.25,1.8,'#E96354')
 route=[pt(float(z['x_m']),float(z['y_m'])) for z in csv.DictReader(open(d/'reference.csv'))]
 p.line(route,fill='#ACBAD0',width=12)
 path=[(float(z['x_m']),float(z['y_m'])) for z in csv.DictReader(gzip.open(d/'ticks.csv.gz','rt'))]
 p.line([pt(*z) for z in path],fill=green if 'G13' in d.name else blue,width=6)
 dot(*path[0],10,'#F5AC25');dot(*path[-1],10,'#903BA9')
 buf=io.BytesIO();im.save(buf,'PNG');buf.seek(0);return buf
a=sheet('地圖情境','場景圖    /    左 G11-J    •    右 G13','同一種子示例。灰線為參考路徑，藍綠線為實走，黃點起步，紫點紀錄終點，紅色為障礙物初始位置與速度方向或門位置。',[16]*10)
a.repeat_rows(0,1);a.freeze_panes(2,0);a.set_paper(8)
for i in range(13):
 A,B=pair(i);x,y=next(((x,y) for x,y in zip(A,B) if x[1] and y[1]),(A[0],B[0]))
 h=2+i*15;a.merge_range(h,0,h,9,f'{i+1:02}    {N[i]}    /    {desc[i]}     •     Seed {x[0]}',title)
 for b,z in enumerate([x,y]):
  a.insert_image(h+1,b*5,'map.png',{'image_data':picture(z),'x_scale':.49,'y_scale':.49,'x_offset':15,'y_offset':5})
  status='合格' if z[1] else z[5]['infeasibility']
  a.merge_range(h+13,b*5,h+13,b*5+4,f'{G[b]}   {status}    實走 {z[2][1]:.2f} m    經過 {float(z[5]["elapsed_s"]):.2f} s',note)
a.set_h_pagebreaks([2+i*15 for i in range(1,13)]);a.fit_to_pages(1,13)
a=sheet('方法與限制','讀表指南    /    模擬資料','Intel Core i5-1145G7E   •   20 Hz   •   地圖解析度 0.05 m   •   無實車感測與 ROS 2 端到端通訊負載。',[20]+[15]*8)
for i,(key,msg) in enumerate([
('G11-J','Hybrid A* + Voronoi + S1 平滑，RPP 提供追蹤參考，PID 控制縱向、MPC 控制轉向，搭配狀態估測、Jerk 限制與精準停靠。'),
('G13','沿用 G11-J，加入出發前迎面衝突預測及八條五次多項式候選路徑。每趟最多一次主動繞行，沒有可行路徑時等待。'),
('條件','完整干擾含定位延遲、掉訊、雜訊、打滑與致動延遲。動態障礙物為模擬圓盤，提供位置與速度。預測採等速度外推。'),
('合格','到達並停止，終點誤差 ≤5 cm、航向誤差 ≤2°，無碰撞或監控停止，滿足物理限制且控制超時比例 ≤1%。'),
('綜合成本 J','J = 0.20 L/25 + 0.20 T/80 + 0.25 E/0.1 + 0.10 j/8 + 0.05 P/100 + 0.20 R/2000。只對合格趟計算，越低越好。'),
('單位','L 為平滑規劃長度 m，T 導航秒數，E 全域偏移 RMSE 以 m 代入，j 為線性 Jerk RMS，P 搜尋 ms，R 為搜尋＋平滑＋累計 callback ms。'),
('解讀','主動繞行會增加全域偏移。規劃長度不含局部繞行，實走長度包含。線性與角度 Jerk 均為 RMS。等待會降低平均週期運算量。'),
('時間限制','圖表中全域搜尋不含 EDT、骨架、平滑與驗證。控制週期是模擬的實測運算耗時，非含雷達、通訊、驅動及制動延遲的反應時間。'),
('不合格代碼','ground_disturbance_limit 為地面運動超限，monitor_stop 為監控停止，timeout 為任務逾時，door_timeout 為等門逾時。'),
('資料來源','jerk_study/results/{Confirm,Dynamic} 與 final13/results/{G13Confirm,G13Dynamic,Pedestrian}。依地圖、情境、種子配對，不含開發與調參。')],3):
 i+=14;a.write(i,0,key,head);a.merge_range(i,1,i,8,msg,note);a.set_row(i,42)
from xlsxwriter.utility import xl_rowcol_to_cell as cell
data=w.add_worksheet('比較圖底表');data.hide()
idx=0
def plot(page,pos,name,cats,series,kind='bar',pc=False,row=2):
 global idx
 a=w.get_worksheet_by_name(page);b=idx;idx+=len(cats)+2
 data.write_column(b,0,cats)
 ch=w.add_chart({'type':kind})
 for j,(legend,src,vals) in enumerate(series,1):
  color=[blue,green,'#D77A29'][j-1]
  for z,(r,c,v) in enumerate(vals):
   if v!=None:data.write_formula(b+z,j,"='"+src+"'!"+cell(r,c),None,v)
  opts=dict(name=legend,categories=[data.name,b,0,b+len(cats)-1,0],values=[data.name,b,j,b+len(cats)-1,j],gap=65)
  if kind=='line':opts.update(line={'color':color,'width':1.75},marker={'type':'circle','size':4,'fill':{'color':color},'border':{'color':color}})
  else:opts.update(fill={'color':color},border={'none':True})
  ch.add_series(opts)
 ch.show_hidden_data();ch.set_title({'name':name,'name_font':{'size':12,'color':navy}})
 ch.set_legend({'position':'bottom','font':{'size':9}} if len(series)>1 else {'none':True})
 ch.set_size({'width':505,'height':326});ch.set_chartarea({'border':{'color':'#DBE7EF'}})
 ax={'num_font':{'size':9},'label_position':'low'}
 if kind=='bar':ch.set_y_axis(dict(ax,reverse=True));ch.set_x_axis(dict(ax,**({'num_format':'0%','max':1} if pc else {})))
 else:ch.set_x_axis(dict(ax,interval_unit=5));ch.set_y_axis(ax)
 a.insert_chart(row,0,ch,{'x_offset':pos*522+4,'y_offset':6})
def pairs(src,rr,col,ids):
 return [(g,src,[(17+2*i+b,col,rr[2*i+b][col]) for i in ids]) for b,g in enumerate(G)]
for page,rr,titles,cols,ids in [
 ('情境比較',summ,['主要情境合格率','未合格趟數對照用指標：主動繞行次數'],[4,6],range(10)),
 ('全域計時',glob,['全域搜尋耗時（ms）','搜尋、平滑與驗證合計（ms）'],[2,5],range(7)),
 ('控制週期',loc,['完整控制週期 P99（ms）','最慢單次控制週期（ms）'],[6,7],range(10))]:
 for pos,c in enumerate(cols):plot(page,pos,titles[pos] if c!=6 or rr!=summ else '各情境主動繞行次數',[N[i] for i in ids],pairs(page,rr,c,ids),pc=c==4)
ids=[3,7,8,9]
for j,c in enumerate([4,5]):
 plot('配對差值',j,['繞行相關情境　實走差值（m）','同一批配對　導航時間差值（s）'][j],[N[i] for i in ids],[('G13 − G11-J','配對差值',[(17+i,c,delta[i][c]) for i in ids])])
for pos,ids in enumerate([list(range(6)),[6,9,11]]):
 plot('繞行計時',pos,['成功選定繞行的週期（ms）','依事件比較完整週期（ms）'][pos],[er[i][pos] for i in ids],[(tm[c-2].split()[0],'繞行計時',[(17+i,c,er[i][c]) for i in ids]) for c in [3,5,7]])
for pos,c in enumerate([15,10]):
 ids=[i for i,r in enumerate(details) if r[0]==N[7] and r[1]==G[0]]
 plot('逐趟紀錄',pos,['停 3 秒再走　逐種子讓行時間（s）','停 3 秒再走　逐種子偏移（cm）'][pos],[str(details[i][2]) for i in ids],[(g,'逐趟紀錄',[(17+i+len(ids)*b,c,details[i+len(ids)*b][c]) for i in ids]) for b,g in enumerate(G)],'line')
for pos,c in enumerate([3,4]):
 plot('圖表數據',pos,['實走距離（m）','導航時間（s）'][pos],N[:9],[(g,'圖表數據',[(17+i,1+2*c+b,metrics[c][1][2*i+b][metrics[c][2]]) for i in range(9)]) for b,g in enumerate(G)])
for pos,c in enumerate([4,8]):
 plot('方法與限制',pos,['合格趟實走距離（m）','合格趟綜合成本 J（低較佳）'][pos],[rows[i][0] for i in [0,2,4]],[(g,'總覽',[(3+i+b,c,rows[i+b][c]) for i in [0,2,4]]) for b,g in enumerate(G)])
for page,txt in [('逐趟紀錄','橫軸為種子編號，連線輔助對照，不代表時間順序。兩圖含失敗趟。下方可篩選完整 1,008 趟資料。'),('方法與限制','各組合格樣本不同。G13 繞過停留行人會偏離原路線，增加 J。請搭配合格率與配對差值判讀。'),('配對差值','圖中僅選有共同合格樣本且出現繞行的四種情境。停 5 秒再走時，G13 平均多走 0.89 m，快約 2.01 s。')]:
 w.get_worksheet_by_name(page).merge_range(15,0,15,8,txt,note)
name='實車選型建議'
a=sheet(name,'實車驗證建議    /    先以 G11-J 建立基準，再驗證 G13 的動態避障','兩組共用全域規劃、循跡與平順控制。用相同路線與干擾對照，可檢驗加入迎面等待和局部繞行後，任務完成率提升多少、要多走多遠。',[16]*10)
plot(name,0,'三類測試的合格率',[rows[i][0] for i in [0,2,4]],[(g,'總覽',[(3+i+b,3,rows[i+b][3]) for i in [0,2,4]]) for b,g in enumerate(G)],pc=True)
ids=[3,4,6,7,8,9]
plot(name,1,'動態情境合格趟數（各 30 趟）',[N[i] for i in ids],pairs('情境比較',summ,3,ids))
for i,(h,t) in enumerate([
 ('01   G11-J 循跡基準','H3–H5 兩組都通過 291/291 趟。平均偏移 0.307 cm，線性 Jerk RMS 0.639 m/s³。先以 G11-J 檢查實車定位、輪速與停靠偏差。'),
 ('02   G13 動態避障','完整動態合格數從 57/90 增至 87/90。多人交會及持續停留均從 0/30 增至 30/30。多人交會的改善也包含出發前等待。'),
 ('03   繞行的代價','停 5 秒再走的 29 對共同合格紀錄中，G13 平均多走 0.89 m、少用 2.01 s。雙人穿越均為 27/30，僅致動延遲時 G13 少通過 1 趟。'),
 ('04   控制時間','128 次選定繞行的完整週期平均 6.48 ms，最大 13.21 ms。兩組所有模擬週期均未超過 50 ms，尚須量測實車感測至致動延遲。'),
 ('05   驗證邊界','目前使用模擬障礙物速度，每趟最多主動繞行一次。先核對車身與制動限制，再以封閉場地測試假人停留、突然改向及連續阻塞。'),
 ('判讀原則','先看安全、合格率與失敗原因，再看同種子的距離、時間及 Jerk。這份對照支持兩組進入實車驗證，尚未證明實車安全或對其他控制器全面領先。')],16):
 a.merge_range(i,0,i,1,h,head);a.merge_range(i,2,i,9,t,note);a.set_row(i,43)
a.fit_to_pages(1,1)
w.close()
