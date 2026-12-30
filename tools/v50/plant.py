"""J280 nonlinear plant + sensor model (identified params from design_lqr.py)."""
import numpy as np
from encoder_scale79 import CNT_PER_RAD
TS=0.003
# Physical sensor transfer, before the controller's installation correction.
# The slopes are from the two measured quadrants. The V84 hanging
# measurement fixes the installation offset; upright is extrapolated.
LOW_CODES_PER_RAD = 1113 / (np.pi / 2)
HIGH_CODES_PER_RAD = 1146 / (np.pi / 2)
MOUNT_OFFSET_RAD = (959 - 952) / LOW_CODES_PER_RAD
class Plant:
    def __init__(s, tau=0.336, Kc=19.15, f0=1.445, damp=0.62, kappa=1.655,
                 deadzone=6, delay=2, spike_p=0.005, noise_raw=0.6, seed=0, gap=(-99,-65),
                 phi0=0.0, x0=0.0, rho=0.0, fc=0.0, backlash=0.0, arm_fc=0.0,
                 cp=None, cn=None, bp=None, bn=None, tau_free=None, sens_tau=0.0, f_link=None, z_link=0.2):
        s.tau=tau; s.K=Kc/CNT_PER_RAD   # rad/s per duty
        s.w2=(2*np.pi*f0)**2; s.c=damp; s.k=kappa; s.dz=deadzone
        s.q=[0]*delay; s.rng=np.random.default_rng(seed)
        s.spike_p=spike_p; s.noise=noise_raw; s.gap=np.radians(gap)
        s.st=np.array([phi0,0.0,x0,0.0])  # phi, phid, x, v
        s.t=0.0
        s.fc=fc  # pendulum Coulomb friction, rad/s^2 (free release 10-25: ~0.79)
        s.bl=backlash/CNT_PER_RAD/2   # half gear backlash, rad (encoder is motor side)
        s.arm_fc=arm_fc             # motor-side Coulomb friction, rad/s^2
        s.xa=x0; s.va=0.0
        # v53 motor friction (duty units, fitted on the v52 SW4 probe): Coulomb cp/cn while
        # moving, breakaway bp/bn from rest. cp=None keeps the old symmetric dead-zone model.
        s.cp=cp; s.cn=cn if cn is not None else cp
        s.bp=bp if bp is not None else cp; s.bn=bn if bn is not None else s.cn
        # v54: inside the gear gap the motor only drives its own rotor, so it accelerates faster
        s.tau_free=tau_free if tau_free is not None else tau
        s.sens_tau=sens_tau; s.phis=phi0   # v55: first-order lag on the angle sensor (s)
        # v55: compliant motor->arm link (SW4 chirp: pendulum lags the motor encoder like a 2nd-order
        # system at ~3.9 Hz). Motor inertia tau_free, arm inertia tau-tau_free (viscous B=1), spring
        # with natural frequency f_link against the arm inertia, damping ratio z_link, gap = backlash.
        s.f_link=f_link; s.z_link=z_link
        s.rho=rho  # pendulum reaction on arm: vd += rho*cos(phi)*phidd (needs rho*kappa<1)
    def deriv(s,st,u):
        phi,phid,x,v=st
        ue=0.0 if abs(u)<=s.dz else u-np.sign(u)*s.dz*0.5  # crude stiction
        if abs(u)<=s.dz and abs(v)<0.05: vd=-v/s.tau
        else: vd=(s.K*ue-v)/s.tau
        A=-s.w2*np.sin(phi)-s.c*phid-s.fc*np.tanh(phid/0.05); cp=np.cos(phi)
        vd=(vd+s.rho*cp*A)/(1-s.rho*s.k*cp*cp)
        phidd=A+s.k*cp*vd
        return np.array([phid,phidd,v,vd])
    def step(s,u_cmd):
        """apply command (duty, -240..240) for one 3ms period, return measurement at end"""
        s.q.append(float(np.clip(u_cmd,-240,240))); u=s.q.pop(0)
        n=12; h=TS/n; codes=[]
        if s.f_link: return s._step_link(u)
        if s.bl>0: return s._step_backlash(u)
        for i in range(n):
            st=s.st
            k1=s.deriv(st,u);k2=s.deriv(st+h/2*k1,u);k3=s.deriv(st+h/2*k2,u);k4=s.deriv(st+h*k3,u)
            s.st=st+h/6*(k1+2*k2+2*k3+k4)
            if i%3==2:  # 4 sub samples per window approximates 16-avg
                codes.append(s.raw(s.st[0]))
        s.t+=TS
        code=135+4*np.mean(codes)
        code=int(np.floor(code))
        if s.rng.random()<s.spike_p: code+=int(s.rng.choice([-1,1])*s.rng.integers(10,36))
        code=int(np.clip(code,135,4227))
        enc=int(np.floor(s.st[2]*CNT_PER_RAD))
        return code,enc
    def _step_backlash(s,u):
        # motor side (encoder) and arm side joined by a dead band of +-bl.
        # In contact the pendulum sees the motor acceleration; free, the arm coasts.
        n=48; h=TS/n; codes=[]
        phi,phid,x,v=s.st
        for i in range(n):
            stuck=False
            if s.cp is None:
                ue=0.0 if abs(u)<=s.dz else u-np.sign(u)*s.dz*0.5
                vd=(s.K*ue-v)/s.tau-s.arm_fc*np.tanh(v/0.05)
            elif v==0.0 and -s.bn<=u<=s.bp:
                vd=0.0; stuck=True                       # stuck (static friction holds)
            else:
                d=np.sign(v) if v!=0.0 else np.sign(u)
                vd=(s.K*(u-d*(s.cp if d>0 else s.cn))-v)/s.tau
            gap=x-s.xa
            contact=abs(gap)>=s.bl-1e-9 and np.sign(v-s.va)==np.sign(gap) or abs(gap)>s.bl
            A=-s.w2*np.sin(phi)-s.c*phid-s.fc*np.tanh(phid/0.05); cp=np.cos(phi)
            if contact and not stuck:
                vd=(vd+s.rho*cp*A)/(1-s.rho*s.k*cp*cp)
                ad=vd
            elif contact: ad=0.0; s.va=0.0
            else:
                ad=0.0
                if not stuck and s.tau_free!=s.tau: vd*=s.tau/s.tau_free
            phidd=A+s.k*cp*ad
            vn=v+h*vd
            if s.cp is not None and v!=0.0 and np.sign(vn)!=np.sign(v) and -s.bn<=u<=s.bp: vn=0.0
            v=vn; x+=h*v
            phid+=h*phidd; phi+=h*phid
            s.va+=h*ad; s.xa+=h*s.va
            gap=x-s.xa
            if abs(gap)>s.bl:              # take up the slack: inelastic impact
                dv=v-s.va; s.va=v; s.xa=x-np.sign(gap)*s.bl
                phid+=s.k*cp*dv
            if s.sens_tau>0: s.phis+=h/s.sens_tau*(((phi-s.phis+np.pi)%(2*np.pi))-np.pi)
            else: s.phis=phi
            if i%12==11: codes.append(s.raw(s.phis))
        s.st=np.array([phi,phid,x,v]); s.t+=TS
        code=int(np.floor(135+4*np.mean(codes)))
        if s.rng.random()<s.spike_p: code+=int(s.rng.choice([-1,1])*s.rng.integers(10,36))
        code=int(np.clip(code,135,4227))
        return code,int(np.floor(x*CNT_PER_RAD))
    def _step_link(s,u):
        n=48; h=TS/n; codes=[]
        phi,phid,x,v=s.st
        Jm=s.tau_free; Ja=max(s.tau-s.tau_free,1e-3)
        wn=2*np.pi*s.f_link; ks=Ja*wn*wn; cs=2*s.z_link*Ja*wn
        for i in range(n):
            e=x-s.xa
            if e>s.bl: Fs=ks*(e-s.bl)+cs*(v-s.va)
            elif e<-s.bl: Fs=ks*(e+s.bl)+cs*(v-s.va)
            else: Fs=0.0
            if s.cp is None:
                ue=0.0 if abs(u)<=s.dz else u-np.sign(u)*s.dz*0.5
                vd=(s.K*ue-v-Fs)/Jm; stuck=False
            elif v==0.0 and -s.bn<=u<=s.bp and abs(Fs)<s.K*(s.bp if Fs<0 else s.bn):
                vd=0.0; stuck=True
            else:
                d=np.sign(v) if v!=0.0 else np.sign(u if u!=0 else -Fs)
                vd=(s.K*(u-d*(s.cp if d>0 else s.cn))-v-Fs)/Jm; stuck=False
            A=-s.w2*np.sin(phi)-s.c*phid-s.fc*np.tanh(phid/0.05); cp=np.cos(phi)
            ad=(Fs/Ja+s.rho*cp*A)/(1-s.rho*s.k*cp*cp)
            phidd=A+s.k*cp*ad
            vn=v+h*vd
            if s.cp is not None and v!=0.0 and np.sign(vn)!=np.sign(v) and -s.bn<=u<=s.bp: vn=0.0
            v=vn; x+=h*v
            s.va+=h*ad; s.xa+=h*s.va
            phid+=h*phidd; phi+=h*phid
            if s.sens_tau>0: s.phis+=h/s.sens_tau*(((phi-s.phis+np.pi)%(2*np.pi))-np.pi)
            else: s.phis=phi
            if i%12==11: codes.append(s.raw(s.phis))
        s.st=np.array([phi,phid,x,v]); s.t+=TS
        code=int(np.floor(135+4*np.mean(codes)))
        if s.rng.random()<s.spike_p: code+=int(s.rng.choice([-1,1])*s.rng.integers(10,36))
        code=int(np.clip(code,135,4227))
        return code,int(np.floor(x*CNT_PER_RAD))
    def raw(s,phi):
        p=(phi+MOUNT_OFFSET_RAD+np.pi)%(2*np.pi)-np.pi
        if s.gap[0]<p<s.gap[1]:
            return 0 if p>(s.gap[0]+s.gap[1])/2 else 1023
        if p<=s.gap[0]: p+=2*np.pi        # side B past gap -> above upright codes
        code = 952 + LOW_CODES_PER_RAD*p if p < np.pi/2 else 2065 + HIGH_CODES_PER_RAD*(p-np.pi/2)
        r=(code-135)/4+s.rng.normal(0,s.noise)
        return float(np.clip(np.round(r),0,1023))
    @property
    def phi(s): return (s.st[0]+np.pi)%(2*np.pi)-np.pi
