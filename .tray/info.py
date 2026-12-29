import sys
sys.path.insert(0,'../tools/gimbal')
from build import *
chunks=json.loads(Path('base.js').read_text()[10:].strip()[:-1])
for c in chunks:
 if c[0]!=0: continue
 if c[1] not in ['6e8094','394759','50647b','8795a7','3b7280','287888']:continue
 m=unpack(c)
 if c[1]=='287888':
  v=np.unique(m.reshape(-1,3),axis=0)
  print(np.unique(v[(abs(v[:,1]-85)<1.6)&(v[:,0]>60),0]));continue
 print(c[1])
 for i,t in enumerate(solids(m)):
  v=t.reshape(-1,3);l=v.min(0);u=v.max(0);p=(l+u)/2
  print(i,*p.round(1),'/',*(u-l).round(1))
