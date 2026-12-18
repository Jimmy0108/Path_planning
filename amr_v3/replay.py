"""Render the two archived G7 trials. World coordinates m, frame times s."""
from PIL import Image,ImageDraw,ImageFont
import csv,gzip,json,math
from pathlib import Path
root=Path('results/P8')
runs=[]
for v in ['reactive','yield']:
 p=root/('M6_'+v+'_401_G7')
 cfg=json.loads((p/'run_config.json').read_text())
 tracks=cfg['settings']['truth']['tracks_m_m_radius_vx_vy']
 if runs:assert tracks==actors
 actors=tracks
 with gzip.open(p/'ticks.csv.gz','rt') as f:runs.append(list(csv.DictReader(f)))
font=lambda n:ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',n)
f,g=font(18),font(14)
frames=[]
for k in range(0,max(map(len,runs))+1,2):
 im=Image.new('RGB',(936,490),'#eef3f6');d=ImageDraw.Draw(im)
 d.text((22,10),f'M6   /   G7     行人橫穿     •     種子 401                                  模擬時間   {k*.05:05.2f} s',font=f,fill='#142f47')
 for i,rows in enumerate(runs):
  x0=20+i*460
  def xy(x,y):return (x0+36*x,440-36*y)
  j=min(k,len(rows));r=rows[min(j,len(rows)-1)]
  end=j==len(rows);t=j*.05
  status=('監督停車，紀錄結束' if not i else '已抵達') if end else {2:'禮讓',5:'保護制動',1:'末端對位'}.get(int(float(r['stage'])),'行進')
  d.text((x0,48),['反應式','主動禮讓'][i]+f'    {t:.2f} s    '+status,font=f,fill=['#a6374d','#007666'][i])
  d.rectangle([xy(0,10),xy(12,0)],'white')
  for x,y,X,Y in cfg['rectangles_m']:d.rectangle([xy(x,Y),xy(X,y)],'#294058')
  d.line([xy(1.3,5),xy(10.7,5)],'#c2d0d8',2)
  d.ellipse([xy(10.5,5.2),xy(10.9,4.8)],outline='#058776',width=3)
  for a,b,rad,v,u in actors:
   x,y=a+v*t,b+u*t
   if .2+rad<y<9.8-rad:
    d.ellipse([xy(x-rad,y+rad),xy(x+rad,y-rad)],'#dc546e')
    d.line([xy(x,y),xy(x,y+u*1.4)],'#a53a52',3)
  x,y,h=[float(r[z]) for z in (['x_next_m','y_next_m','theta_next_rad'] if end else ['x_m','y_m','theta_rad'])]
  d.line([xy(1.3,5),xy(x,y)],'#139b96',3)
  def pt(a,b):return xy(x+a*math.cos(h)-b*math.sin(h),y+a*math.sin(h)+b*math.cos(h))
  d.polygon([pt(a,b) for a,b in [(-.4,-.3),(.4,-.3),(.4,.3),(-.4,.3)]],'#00709c')
  d.polygon([pt(.31,0),pt(-.1,.19),pt(-.1,-.19)],'white')
 d.text((22,451),'藍色車體  /  粉紅行人  /  綠圈終點       各畫面於該次紀錄結束時定格       Kinematic Replay   •   2×',font=g,fill='#15384d')
 frames.append(im.quantize(64))
frames[0].save('reports/maps/M6_G7.gif',save_all=True,append_images=frames[1:],duration=[50]*(len(frames)-1)+[1600],loop=0,optimize=False)
print(Image.open('reports/maps/M6_G7.gif').n_frames)
