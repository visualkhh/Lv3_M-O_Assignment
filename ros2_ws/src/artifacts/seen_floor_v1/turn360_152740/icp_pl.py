import numpy as np, math
def normals(A, k=6):
    d2=((A[:,None,:]-A[None,:,:])**2).sum(-1); idx=np.argsort(d2,1)[:,:k]
    Nn=np.zeros_like(A); good=np.zeros(len(A),bool)
    for i in range(len(A)):
        P=A[idx[i]]; 
        if np.sqrt(d2[i,idx[i][-1]])>0.15: continue
        C=np.cov((P-P.mean(0)).T); w,v=np.linalg.eigh(C)
        if w[0] < 0.2*w[1]: Nn[i]=v[:,0]; good[i]=True
    return Nn, good
def icp_pl(A,B,init=(0,0,0),iters=50,trim=0.8,pair_d=0.10):
    A=np.asarray(A,float); B=np.asarray(B,float)
    Nn,good=normals(A); A2=A[good]; N2=Nn[good]
    c,s=math.cos(init[2]),math.sin(init[2]); x=np.array(init,float)
    for it in range(iters):
        c,s=math.cos(x[2]),math.sin(x[2]); R=np.array([[c,-s],[s,c]])
        Bt=B@R.T+x[:2]
        d2=((Bt[:,None,:]-A2[None,:,:])**2).sum(-1); j=d2.argmin(1); dm=np.sqrt(d2[np.arange(len(Bt)),j])
        gate=pair_d if it>3 else max(pair_d,0.30)
        ok=np.where(dm<gate)[0]
        if len(ok)<10: return x, float('inf'), 0.0
        keep=ok[np.argsort(dm[ok])[:max(10,int(len(ok)*trim))]]
        p=Bt[keep]; q=A2[j[keep]]; n=N2[j[keep]]
        r=((p-q)*n).sum(1)
        # d/dth of p about origin of rotation: p rotates: dp/dth = [-(p_y - ty), (p_x - tx)]
        pr=p-x[:2]
        J=np.c_[n[:,0], n[:,1], -pr[:,1]*n[:,0]+pr[:,0]*n[:,1]]
        dx=np.linalg.lstsq(J,-r,rcond=None)[0]
        x=x+dx
        if np.abs(dx).max()<1e-6: break
    c,s=math.cos(x[2]),math.sin(x[2]); R=np.array([[c,-s],[s,c]]); Bt=B@R.T+x[:2]
    dm=np.sqrt(((Bt[:,None,:]-A[None,:,:])**2).sum(-1).min(1)); ok=dm<pair_d
    rms=float(np.sqrt((np.sort(dm[ok])[:max(1,int(ok.sum()*trim))]**2).mean())) if ok.any() else float('inf')
    return x, rms, float(ok.mean())
