"""Offline physical design for v69 estimator and incremental feedback."""
import numpy as np
from encoder_scale79 import CNT_PER_RAD
from scipy.signal import cont2discrete
from scipy.linalg import solve_discrete_are
TS=.003
def design(tau=.125,Kc=13,lag=.013,delay=2,effort=20,increment=4,angle=.05,rate=1.,arm=.5,velocity=3.,dob=0,qomega=.02):
    k=1.655;rho=.15;D=1-rho*k;g=(2*np.pi*1.54)**2;d=.3;K=Kc/CNT_PER_RAD
    A=np.array([[0,1,0,0],[g/D,-d/D,0,k/tau/D],[0,0,0,1],[-rho*g/D,rho*d/D,0,-1/tau/D]])
    B=np.array([[0],[-k*K/tau/D],[0],[K/tau/D]])
    ad,bd,_,_,_=cont2discrete((A,B,np.eye(4),np.zeros((4,1))),TS)
    N=4+delay+1;Aa=np.zeros((N,N));Ba=np.zeros((N,1));Aa[:4,:4]=ad
    if delay:
        Aa[:4,4]=bd[:,0]
        for i in range(delay-1):Aa[4+i,5+i]=1
        Aa[4+delay-1,-1]=1;Ba[4+delay-1]=1
    else:Aa[:4,-1]=bd[:,0];Ba[:4,0]=bd[:,0]
    Aa[-1,-1]=1;Ba[-1]=1
    Q=np.diag([1/angle**2,1/rate**2,1/arm**2,1/velocity**2]+[0]*delay+[1/effort**2]);rr=np.array([[1/increment**2]])
    S=solve_discrete_are(Aa,Ba,Q,rr);gain=np.linalg.solve(rr+Ba.T@S@Ba,Ba.T@S@Aa).ravel()
    # Five-state sensor-lag model, Kalman update observes ADC angle and raw motor encoder.
    Ac=np.zeros((5,5));Bc=np.zeros((5,1));Ac[:4,:4]=A;Bc[:4]=B
    Ac[4,0]=1/lag;Ac[4,4]=-1/lag
    F,G,_,_,_=cont2discrete((Ac,Bc,np.eye(5),np.zeros((5,1))),TS)
    C=np.zeros((2,5));C[0,4]=1;C[1,2]=1
    Qe=np.diag([2e-7,qomega,2e-7,.03,1e-7]);Re=np.diag([.002**2,(1/CNT_PER_RAD)**2/12])
    if dob:
        F6=np.zeros((6,6));F6[:5,:5]=F;F6[:5,5]=G[:,0];F6[5,5]=1
        G6=np.zeros((6,1));G6[:5]=G
        C6=np.zeros((2,6));C6[:,:5]=C
        F,G,C=F6,G6,C6;Qe=np.diag([2e-7,qomega,2e-7,.03,1e-7,dob**2])
    Pe=solve_discrete_are(F.T,C.T,Qe,Re);L=Pe@C.T@np.linalg.inv(C@Pe@C.T+Re)
    return dict(gain=gain,F=F,G=G.ravel(),C=C,L=L,delay=delay,dob=bool(dob))
