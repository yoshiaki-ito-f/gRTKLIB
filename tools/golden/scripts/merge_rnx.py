import sys
out,files=sys.argv[1],sys.argv[2:]
def parse(f):
    L=open(f).read().split('\n'); h=next(i for i,l in enumerate(L) if 'END OF HEADER' in l)
    T={};s=None
    for l in L[:h]:
        if l[60:].startswith('SYS / # / OBS TYPES'):
            if l[0]!=' ': s=l[0];T[s]=[]
            T[s]+=l[6:60].split()
    return L[:h+1],T,L[h+1:]
P=[parse(f) for f in files]
A={}
for _,T,_ in P:
    for s in T:
        A.setdefault(s,[]); A[s]+=[t for t in T[s] if t not in A[s]]
o=[];done=False
for l in P[0][0]:
    if l[60:].startswith('SYS / # / OBS TYPES'):
        if not done:
            for s in A:
                for k in range(0,len(A[s]),13):
                    o.append(((f"{s}  {len(A[s]):3d}" if k==0 else ' '*6)+''.join(' '+t for t in A[s][k:k+13])).ljust(60)+'SYS / # / OBS TYPES')
            done=True
    elif 'TIME OF LAST' in l: pass
    else: o.append(l)
for _,T,B in P:
    for l in B:
        if not l: continue
        if l[0]=='>' or l[0] not in T: o.append(l); continue
        d={t:l[3+16*i:19+16*i].ljust(16) for i,t in enumerate(T[l[0]])}
        o.append((l[:3]+''.join(d.get(t,' '*16) for t in A[l[0]])).rstrip())
open(out,'w').write('\n'.join(o)+'\n')
