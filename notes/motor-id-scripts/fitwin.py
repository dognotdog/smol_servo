import numpy as np,sys
d=np.load(sys.argv[1]); H=160; dt=50e-6
chans={'mean':(d[:,1]+d[:,2]-d[:,3]-d[:,4])/4,'X':(d[:,1]+d[:,2])/2,'-Y':-(d[:,3]+d[:,4])/2}
def ls(t,y,tau):
    A=np.column_stack([np.ones_like(t),np.exp(-t/tau)]); c,_,_,_=np.linalg.lstsq(A,y,rcond=None); return c,np.sqrt(np.mean((y-A@c)**2))
g=np.geomspace(1e-4,3e-2,600)
for q in range(4):
    for n,v in chans.items():
        y=v[(q*H+2+np.arange(H))%(4*H)]; out=[]
        for k0 in (3,10,20,40):
            k=np.arange(k0,H); t=k*dt; b=min(g,key=lambda x:ls(t,y[k],x)[1]); out.append(f"k{k0}:{b*1e3:.2f}")
        print(q,'drive' if q%2==0 else 'free ',f"{n:5s}",' '.join(out))
