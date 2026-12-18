"""Development-only motion tests in SI/rad. No sealed maps."""
from campaign import batch,target,full,six,old
a=dict(old,observer=True)
b=dict(a,jerk_control=True)
c=dict(b,preview=True,N=12,window_m=1.45,S=.22,R=.16,Kp=.3,Ki=.32,Kd=.002)
d=dict(c,reg_radius=.65,speed=.50)
treatments={'A_old':('G11',old),'B_observe':('G11',a),'C_slew':('G11',b),'D_preview':('G11',c),
            'E_fast':('G11',d),'F_G6':('G6',six),'G_G6j':('G6',dict(six,observer=True,jerk_control=True,window_m=1.45)),
            'H_G8j':('G8',d)}
if __name__=='__main__':
    batch('Scout',treatments,[('ideal',[('Test',1),('M1',2),('M2',1),('M3',1)],[6400],[],'base'),
              ('stress',[('M1',2),('M2',1),('M3',1)],[6401,6402],full,'base')])
