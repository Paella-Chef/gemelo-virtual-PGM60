import trimesh, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from params import *
from kin import fk, ik
D='out/geometria/STL/'
cols={'Estructura':'#c8ccd0','Cinta_FlexLink':'#9fa3a8','Tope_PSTOP_dedo':'#222','Tope_STOP_dedo':'#222','Centrador_LOC':'#555',
'Pale_base':'#8c8c90','Pale_placa_Duplo':'#f8d00c','Surtidor':'#dde','Piezas_en_surtidor':'#f2cc0c','Referencia_figura_montada':'#d81a1a'}
def chain(q):
    from scipy.spatial.transform import Rotation as R
    from kin import D1,A2,A3X,A3Z,D6
    q1,q2,q3,q4,q5,q6=q
    R1=R.from_euler('z',q1); R2=R1*R.from_euler('y',q2)
    j2=np.array([0,0,D1]); j3=j2+R2.apply([0,0,A2]); R3=R2*R.from_euler('y',q3)
    wc=j3+R3.apply([A3X,0,A3Z]); fl,_=fk(q)
    return [b2w(p) for p in ([0,0,0],j2,j3,wc,fl)]
qs={}
from kin import RelTool
for name,t in (('pale',pPale1),('surt',psurt)):
    s,e=ik(t,tPinza60); qs[name]=s
for view,(el,az) in {'iso':(22,-60),'top':(89,-90),'side':(5,0)}.items():
    fig=plt.figure(figsize=(10,9)); ax=fig.add_subplot(111,projection='3d')
    for n,c in cols.items():
        m=trimesh.load(D+n+'.stl')
        ax.add_collection3d(Poly3DCollection(m.triangles,facecolor=c,edgecolor='none',alpha=0.85 if n!='Estructura' else 0.35))
    for nm,col in (('pale','r'),('surt','b')):
        P=np.array(chain(qs[nm])); ax.plot(P[:,0],P[:,1],P[:,2],'-o',color=col,lw=4)
    ax.set_xlim(-900,1000);ax.set_ylim(-1100,800);ax.set_zlim(0,1900)
    ax.set_box_aspect((1900,1900,1900)); ax.view_init(el,az); ax.set_xlabel('X');ax.set_ylabel('Y')
    plt.tight_layout(); plt.savefig(f'out/preview_{view}.png',dpi=70)
print('ok')
