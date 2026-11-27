#!/usr/bin/env python3
# usage: xref.py callers|callees|grep|dis <regex>   (cache: text.asm, funcs.txt)
import sys,re,bisect,pickle,os
D=os.path.dirname(os.path.abspath(__file__))
F=[(int(a,16),n) for a,n in (l.rstrip('\n').split('\t',1) for l in open(D+'/funcs.txt'))]
A=[a for a,_ in F]
def fn(x):
    i=bisect.bisect_right(A,x)-1
    return F[i] if i>=0 else (0,'?')
pk=D+'/insns.pkl'
if os.path.exists(pk): I=pickle.load(open(pk,'rb'))
else:
    I=[]
    r=re.compile(r'^\s*([0-9a-f]+):\s+(.*)$')
    for l in open(D+'/text.asm'):
        m=r.match(l)
        if m: I.append((int(m.group(1),16),m.group(2).replace('\t',' ')))
    pickle.dump(I,open(pk,'wb'))
IA=[a for a,_ in I]
cmd,pat=sys.argv[1],re.compile(sys.argv[2])
tgt=re.compile(r'^(call|jmp)\s+0x([0-9a-f]+)')
if cmd in('callers','callees'):
    res=set()
    for a,t in I:
        m=tgt.match(t)
        if not m: continue
        dst=int(m.group(2),16); df=fn(dst); sf=fn(a)
        if df[0]!=dst: continue
        if cmd=='callers' and pat.search(df[1]) and sf[0]!=df[0]: res.add((sf[1],m.group(1),df[1].split('(')[0][-60:]))
        if cmd=='callees' and pat.search(sf[1]) and sf[0]!=df[0]: res.add((df[1],m.group(1),''))
    for r in sorted(res): print(*r,sep=' | ')
elif cmd=='grep':
    c={}
    for a,t in I:
        if pat.search(t): f=fn(a)[1]; c[f]=c.get(f,0)+1
    for f,n in sorted(c.items(),key=lambda x:-x[1]): print(n,f)
elif cmd=='dis':
    for i,(a,n) in enumerate(F):
        if pat.search(n):
            e=F[i+1][0] if i+1<len(F) else a+0x1000
            print('==',n)
            j=bisect.bisect_left(IA,a)
            while j<len(I) and I[j][0]<e:
                t=I[j][1]; m=tgt.match(t)
                if m:
                    d=fn(int(m.group(2),16))
                    if d[0]==int(m.group(2),16): t+='  ; '+d[1].split('(')[0][-70:]
                print('%x %s'%(I[j][0],t)); j+=1
