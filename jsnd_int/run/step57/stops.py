import re,sys,bisect,collections
for fn in sys.argv[1:]:
    S=[];E=[]
    for l in open(fn,errors='ignore'):
        l=re.sub(r'\x1b\[[0-9;]*m','',l)
        m=re.search(r'\[(\d{10}\.\d+)\].*ego_s=([\d.]+)',l)
        if m: S.append((float(m[1]),float(m[2])));continue
        m=re.search(r'\[(\d{10}\.\d+)\].*STOP requested: ([^ ]+)',l)
        if m: E.append((float(m[1]),m[2].strip()))
    ts=[a for a,_ in S]
    c=collections.Counter()
    for t,r in E:
        i=bisect.bisect(ts,t)
        if 0<i<len(ts):
            (t0,s0),(t1,s1)=S[i-1],S[i]; s=s0+(s1-s0)*(t-t0)/max(t1-t0,1e-3) if s1>=s0 else s0
        else: s=-1
        c[(round(s),r.split(':')[0][:30]+':'+(r.split(':')[1][:20] if ':' in r else ''))]+=1
    print('==',fn)
    for k,v in sorted(c.items()): print(k,v)
