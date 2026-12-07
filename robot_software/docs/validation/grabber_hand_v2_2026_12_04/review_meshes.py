from pathlib import Path
import struct,json
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
root=Path('/tmp/pinchy-hand-v2-20261204')
def mesh(p):
 raw=p.read_bytes();n=struct.unpack_from('<I',raw,80)[0]
 return np.frombuffer(raw,offset=84,count=n,dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]))['vertices'].astype(float)
def section(tri,axis,level):
 lines=[];dims=[i for i in range(3) if i!=axis]
 for row in tri:
  points=[]
  for a,b in [(row[0],row[1]),(row[1],row[2]),(row[2],row[0])]:
   if (a[axis]<level<b[axis]) or (b[axis]<level<a[axis]):points.append((a+(level-a[axis])/(b[axis]-a[axis])*(b-a))[dims])
  if len(points)==2:lines.append(points)
 return lines
fig,axes=plt.subplots(1,3,figsize=(13,5))
for ax,z in zip(axes,[.5,2.,3.5]):
 for name,color,label in [('Key 3','tab:orange','Earlier Key 3'),('Key 1','tab:blue','Installed Key 1')]:
  tri=mesh(next(root.rglob(name+'*.stl')));ax.add_collection(LineCollection(section(tri,2,z),colors=color,linewidths=1.,label=label))
 ax.autoscale();ax.set_aspect('equal');ax.set_title(f'Key slices at print Z={z} mm');ax.set_xlabel('X (mm)');ax.set_ylabel('Y (mm)');ax.grid(True);ax.legend()
fig.tight_layout();fig.savefig('/tmp/pinchy-v2-key-comparison.png',dpi=160)
# Locate assembled component bounds without assuming print-part coordinates.
tri=mesh(next(root.glob('Whole*.stl')));verts,ids=np.unique(np.round(tri.reshape(-1,3),5),axis=0,return_inverse=True);faces=ids.reshape(-1,3)
edges=np.vstack([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]);graph=coo_matrix((np.ones(len(edges)),(edges[:,0],edges[:,1])),shape=(len(verts),len(verts)))
n,labels=connected_components(graph,directed=False);rows=[]
for i in range(n):
 v=verts[labels==i]
 if len(v)>=20:rows.append(dict(vertices=len(v),min_mm=v.min(0).tolist(),max_mm=v.max(0).tolist()))
Path('/tmp/pinchy-v2-components.json').write_text(json.dumps(sorted(rows,key=lambda r:-r['vertices']),indent=2)+'\n')
print('Assembled components:',n)
print(json.dumps(sorted(rows,key=lambda r:-r['vertices'])[:15],indent=2))
