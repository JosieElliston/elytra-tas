# two flights around a crossover (A to tick x, then B): top and side views, speed, energy and lag at the same place (2026-12-10)
import json, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D='/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/library/'
b=lambda n: np.array(min(json.load(open(D+n+'.json'))['flights'], key=lambda f:f['value'])['x'])
val=lambda n: min(f['value'] for f in json.load(open(D+n+'.json'))['flights'])
G=0.08
pairs=[('p16k_s3','rtc20_s6',96,'g2p_s1'),('rtc20_s5','rtc20_s6',96,'pv2'),('rtc20_s5','rt20_s6',94,None)]
CA,CB,CC='#0072B2','#E69F00','#000000'
fig,ax=plt.subplots(3,5,figsize=(22,12.5))
for r,(a,bn,x,cn) in enumerate(pairs):
    A=b(a); B=b(bn); C=b(cn) if cn else None
    h=A[x,3:6].copy(); h[1]=0; h/=np.linalg.norm(h); side=np.array([-h[2],0,h[0]]); o=A[x,:3]
    yref=A[x-45:x+90,1].min()
    def proj(X): d=X[:,:3]-o; return d@h, d@side, d[:,1]
    def same(X):  # each state of A: X's nearest point -> (A tick, X tick lag, X state)
        out=[]
        for t in range(len(A)):
            d=np.linalg.norm(X[:,:3]-A[t,:3],axis=1); k=int(d.argmin())
            k0=min(k,len(X)-2); sg=X[k0+1,:3]-X[k0,:3]; f=float(np.clip(np.dot(A[t,:3]-X[k0,:3],sg)/np.dot(sg,sg),-1,1))
            out.append((t,k0+f-t,X[k0]*(1-f)+X[k0+1]*f,d[k]))
        return out
    lo,hi=x-45,min(x+90,len(A)-1)
    for X,c,lab,lw in [(A,CA,f'A {a} ({val(a):.2f})',1.8),(B,CB,f'B {bn} ({val(bn):.2f})',1.8)]+([(C,CC,f'the cross ({val(cn):.2f})',1.2)] if cn is not None else []):
        s=same(X); ts=np.array([q[0] for q in s])[lo:hi]; st=np.array([q[2] for q in s])[lo:hi]; dd=np.array([q[3] for q in s])[lo:hi]
        lg=np.array([q[1] for q in s])[lo:hi]
        # path: X's own states over the matched ticks
        kk=np.clip(np.round(ts+lg).astype(int),0,len(X)-1); P=X[kk[0]:kk[-1]+1]
        al,sd,up=proj(P)
        ax[r,0].plot(al,sd,c,lw=lw,label=lab); ax[r,1].plot(al,up,c,lw=lw)
        sp=np.linalg.norm(st[:,3:6],axis=1)
        ax[r,2].plot(ts,sp,c,lw=lw)
        ax[r,3].plot(ts,np.sqrt(np.maximum(sp**2+2*G*(st[:,1]-yref),0)),c,lw=lw)
        ax[r,4].plot(ts,lg,c,lw=lw)
        for t in range(lo,hi,10):
            k=int(np.clip(round(t+s[t][1]),0,len(X)-1)); p=X[k:k+1]; q=proj(p); ax[r,0].plot(q[0],q[1],'o',c=c,ms=3); ax[r,1].plot(q[0],q[2],'o',c=c,ms=3)
    ax[r,0].plot(0,0,'x',c='#D55E00',ms=10,mew=2); ax[r,1].plot(0,0,'x',c='#D55E00',ms=10,mew=2)
    for j in (2,3,4): ax[r,j].axvline(x,c='#D55E00',lw=1,ls='--')
    ax[r,0].set_title(f'{a} to t{x}, then {bn}: top view'); ax[r,0].legend(fontsize=8); ax[r,0].set_aspect('equal','datalim')
    ax[r,1].set_title('side view'); ax[r,2].set_title('speed (b/t) at the same place')
    ax[r,3].set_title(f'energy: speed at the window\'s lowest point (b/t)'); ax[r,4].set_title('ticks behind A at the same place')
    ax[r,0].set_xlabel(f"along A's heading at t{x} (blocks)"); ax[r,0].set_ylabel('sideways'); ax[r,1].set_xlabel(f"along A's heading at t{x}"); ax[r,1].set_ylabel('up')
    for j in (2,3,4): ax[r,j].set_xlabel("A's tick past t222 (nearest point)")
    for j in range(5): ax[r,j].grid(alpha=0.3)
fig.suptitle('Why the later flight is slower at the crossover (x) and still faster after: A, B and the cross, A\'s ticks -45..+90, dots every 10 ticks', y=0.995)
fig.tight_layout(); fig.savefig('/Users/josie/programming_local/elytra-tas/solver/courses/academy/runs/beam/join_crossover.png',dpi=95); print('ok')
