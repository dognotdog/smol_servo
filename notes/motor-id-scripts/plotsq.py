import re,sys,numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
src,out=sys.argv[1],sys.argv[2]
rows=[]
for l in open(src):
    m=re.search(r'sqd (\d+(?: \S+)+)\s*$',l)
    if m: rows.append([float(x) for x in m.group(1).split()])
d=np.array(rows); d=d[np.argsort(d[:,0])]
np.save(out.replace('.png','.npy'),d)
na=4 if d.shape[1]>7 else 3
fig,ax=plt.subplots(na,1,figsize=(13,3*na),sharex=True)
k=d[:,0]
for i,n in enumerate(['A0','A1','B0','B1','C0','C1']):
    ax[i//2].plot(k,d[:,1+i],lw=1.2 if i%2==0 else 0.8,ls='-' if i%2==0 else '--',label=n)
if na==4: ax[3].plot(k,d[:,7],lw=1,color='k',label='angle (counts)')
for a in ax:
    a.grid(alpha=.3); a.legend(loc='upper right')
    for q in range(5): a.axvline(q*(len(k)//4),color='k',lw=0.5)
ax[0].set_title(src)
ax[2].set_xlabel('segment (160 per part: V1, free, V2, free)')
fig.tight_layout(); fig.savefig(out,dpi=75)
