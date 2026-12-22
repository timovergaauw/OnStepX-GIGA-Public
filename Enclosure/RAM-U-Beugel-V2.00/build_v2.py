import trimesh,numpy as np
from scipy.spatial import Delaunay
from shapely.geometry import Polygon
m=trimesh.load('/mnt/data/part_2.stl');m.merge_vertices(digits_vertex=5)
zcut=25.15
base=trimesh.intersections.slice_mesh_plane(m,plane_normal=[0,0,-1],plane_origin=[0,0,zcut],cap=False);base.merge_vertices(digits_vertex=5)
e,c=np.unique(base.edges_sorted,axis=0,return_counts=True);bo=e[c==1];outer=np.unique(bo)
assert np.allclose(base.vertices[outer,2],zcut)
R=12.61;cz=30.15+np.sqrt(R*R-5*5)
N=144
angles=np.linspace(0,np.pi*2,N,endpoint=False)
profiles=[(zcut,5.7),(25.85,5.0),(30.15,5.0)]
theta0=np.arccos((30.15-cz)/R)
for theta in np.linspace(theta0,0,85)[1:-1]: profiles.append((cz+R*np.cos(theta), R*np.sin(theta)))
verts=[]
for z,r in profiles:
 for th in angles:verts.append([r*np.cos(th),r*np.sin(th),z])
verts.append([0,0,cz+R]);verts=np.array(verts)
faces=[]
for k in range(len(profiles)-1):
 for i in range(N):
  a=k*N+i;b=k*N+(i+1)%N;c=(k+1)*N+i;d=(k+1)*N+(i+1)%N
  faces.extend([[a,b,c],[b,d,c]])
top=len(verts)-1
for i in range(N):faces.append([(len(profiles)-1)*N+i,(len(profiles)-1)*N+(i+1)%N,top])
head=trimesh.Trimesh(vertices=verts,faces=faces,process=False)
head.fix_normals()
print('HEAD boundary',head.is_watertight,len(head.faces),head.bounds)
V=np.vstack([base.vertices,head.vertices]);offset=len(base.vertices)
idx=np.r_[outer,np.arange(N)+offset]
xy=V[idx,:2]
tris=Delaunay(xy).simplices
innerpoly=Polygon(V[np.arange(N)+offset,:2])
keep=[]
for t in tris:
 tri=Polygon(xy[t]);
 if innerpoly.covers(tri.representative_point()):continue
 keep.append(idx[t])
F=np.vstack([base.faces,head.faces+offset,np.array(keep,dtype=int)])
final=trimesh.Trimesh(vertices=V,faces=F,process=False)
final.merge_vertices(digits_vertex=5);final.remove_unreferenced_vertices();final.fix_normals()
e,c=np.unique(final.edges_sorted,axis=0,return_counts=True)
print('FINAL',final.is_watertight, 'unpaired',sum(c!=2),'faces',len(final.faces),'bounds',final.bounds,'volume',final.volume)
print('components',len(final.split(only_watertight=False)))
final.export('/mnt/data/OnStepX-GIGA-RAM-U-Beugel-V2.00.stl')
