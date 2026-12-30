"""Conservative short-horizon capture-brake feasibility experiment, no hardware."""
import math
from encoder_scale79 import CNT_PER_RAD as CNT
TS=.003;BAM=65536/(2*math.pi)

def feasible(psi,w,x,v):
    sign=1 if w>=0 else -1
    theta=sign*psi/BAM;omega=abs(w)/(BAM*TS*256)
    xx=sign*x/256/CNT;vv=sign*v/256/TS/CNT
    if not(-math.radians(35)<theta<math.radians(15) and 7<omega<14 and abs(x)<200*256 and abs(v)<1600*.003*256):return False
    for Kc,tau,k in ((10,.18,1.4),(13,.125,1.655),(16,.09,1.8)):
        th=theta+.04;om=omega+.5;ax=xx;av=vv+.25
        for j in range(160):
            # Three pending samples may still contain an adverse old command.
            u=-240 if j<9 else 240
            friction=48 if av>=0 else 0
            A=(2*math.pi*1.54)**2*math.sin(th)-.3*om-.79*math.tanh(om/.05)
            ct=math.cos(th);D=1-.15*k*ct*ct
            ad=((Kc/CNT*(u-friction)-av)/tau-.15*ct*A)/D
            pd=A-k*ct*ad
            av+=.001*ad;ax+=.001*av;om+=.001*pd;th+=.001*om
            if abs(th)>math.radians(42) or abs(ax)>430/CNT:return False
            if j>=9 and om<=4:
                if abs(th)>math.radians(28):return False
                break
        else:return False
    return True

if __name__=='__main__':
    for omega in (7.5,9,10,11,12,13):
        print(omega,[deg for deg in range(-35,16,5) if feasible(round(deg*BAM*math.pi/180),round(omega*BAM*TS*256),0,0)])
