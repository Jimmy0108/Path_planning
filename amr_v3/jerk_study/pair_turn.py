from pathlib import Path
s=Path('pair_lineup.py').read_text().replace("code=Path('pair_arch.py').read_text()", "code=Path('pair_arch.py').read_text().replace('G11J_G13_architecture.xlsx','G11J_G13_turn.xlsx')")
exec(s[:s.rindex('exec(code[')])
exec(code[code.index('prev=[]'):code.rindex('exec(')])
def params(d):
 r=json.load(open(d/'run_config.json'))
 return r['protocol']['vehicle'],next(v['algorithm_override'] for v in r.values() if isinstance(v,dict) and 'algorithm_override' in v)
v,c=params(runs[0,G[0]][0][4]);v2,c2=params(runs[0,G[1]][0][4])
assert v==v2 and all(c[k]==c2[k] for k in ['av','aw','jv','jw','speed','lookahead','reg_radius','inner_yaw','park_m'])
u=v['assumed']
a=page('底盤與轉向參數','G11-J   /   G13     •     差速底盤與轉向參數','兩組共用同一組底盤與控制設定。橙色項目為模擬假設，尚未由實車規格或量測確認。角速度指車體偏航率，輪速指輪軸端。')
a.activate();a.set_paper(8);a.set_tab_color('#D77A29')
def line(i,vals,f):
 for (l,r),t in zip([(0,1),(2,3),(4,5),(6,9)],vals):box(i,l,r,t,f,23)
line(2,['參數來源','項目','兩組共用值','單位與解讀'],dark)
items=[
('輪半徑',v['wheel_radius_m'],'m，左右輪同半徑'),
('左右輪距',v['track_m'],'m，半輪距 0.238485 m'),
('最大前進速度',v['v_max_mps'],'m/s，直線速度上限'),
('最大角速度',u['omega_max_radps'],'rad/s，約 68.75°/s，左右對稱'),
('最大角加速度',u['alpha_radps2'],'rad/s²，約 137.51°/s²'),
('最大線加速度',u['accel_mps2'],'m/s²，減速使用相同幅值限制'),
('單輪最大角速度',u['wheel_speed_radps'],'rad/s，約 95.49 rpm，非馬達端'),
('單輪最大角加速度',u['wheel_accel_radps2'],'rad/s²，同時限制加速與轉向'),
('致動器時間常數',u['tau_s'],'s，一階響應模型'),
('車體長 × 寬','0.80 × 0.60','m，車軸置中，安全距離 0.10 m'),
('運動模式','前進、原地旋轉','禁止車體倒車，允許兩輪反向原地轉向'),
('巡航速度設定',c['speed'],'m/s，控制週期 0.05 s'),
('RPP 前視距離',c['lookahead'],'m，沿路徑選取追蹤參考'),
('RPP 調速半徑',c['reg_radius'],'m，曲率調速門檻，非物理最小轉彎半徑'),
('線加速度整形',c['av'],'m/s²，正常循跡及停靠'),
('角加速度整形',c['aw'],'rad/s²，低於模擬硬限制 2.4'),
('線性 Jerk 整形',c['jv'],'m/s³，指令變化目標'),
('角度 Jerk 整形',c['jw'],'rad/s³，地面實際值可受打滑或制動影響'),
('停靠原地對正上限',.94,'rad/s，停靠階段的對正指令上限'),
('切換原地對正距離',c['park_m'],'m，已進入精準停靠時使用'),
('內部停止航向門檻',c['inner_yaw'],'rad，約 0.286°，最終驗收另採 2°')]
for n,(label,value,desc) in enumerate(items):
 tag,f=('車主提供',common) if n<3 else ('模擬假設',wait) if n<11 else ('控制器設定',mint)
 line(n+3,[tag,label,round(value,7) if isinstance(value,float) else value,desc],f)
full(24,'差速耦合限制     v + 0.238485 × |ω| ≤ 0.80 m/s，且 |ω| ≤ 1.20 rad/s。下表為理論速度上界，未計入加速過程。',dark,24)
for i,(t,values) in enumerate([('偏航率 |ω|（rad/s）',[0,.3,.6,.9,1.2]),('前進上限（m/s）',[.8-.238485*k for k in [0,.3,.6,.9,1.2]])],25):
 box(i,0,3,t,common,22)
 for j,z in enumerate(values):a.write(i,4+j,round(z,6),plain)
full(27,'右輪角速度 = (v + 0.238485 ω) / 0.08，左輪角速度 = (v − 0.238485 ω) / 0.08。正角速度為左轉。原地轉向時兩輪反向等速。',note,24)
full(28,'資料來源：兩組 H3 凍結試驗 run_config.json、control.py 與 motion.py。部署前需核對輪軸規格、負載下的加減速、角速度、制動與打滑。',note,24)
exec('\n'.join(src[2:]))
