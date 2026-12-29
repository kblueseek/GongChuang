exec(open('info.py').read().split('for c in chunks:')[0])
for col,ids in [('3b7280',[0,2,3]),('8795a7',[0,1,2]),('6e8094',[0,8,11])]:
 for i in ids:
  v=solids(unpack(next(c for c in chunks if c[0]==0 and c[1]==col)))[i].reshape(-1,3)
  print(col,i,v.min(0),v.max(0))
  if col=='3b7280' and i==0:
   print('radius',np.linalg.norm(v[:,:2]-[-90.1,97],axis=1).max())
   w=[-4.9,187,0]-v
   print('overlap',w[(w[:,1]<42)&(w[:,0]>95)].shape)
