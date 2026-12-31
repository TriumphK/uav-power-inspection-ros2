# 本地预览：把 sdf 拆成三角形，交给 rast 光栅化。view(sdf, 相机...) 
import math, os, re, struct, subprocess, sys
import numpy as np, cv2
from lxml import etree
def rpy(r,p,y):
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
def pose(e):
    T=np.eye(4)
    if e is not None and e.text:
        v=[float(k) for k in e.text.split()]; T[:3,:3]=rpy(*v[3:6]); T[:3,3]=v[:3]
    return T
class Scene:
    def __init__(s): s.mats=[]; s.tris=[]; s.texs=[]; s.tid={}; s.cache={}; s.sky=(.6,.7,.9); s.sun=(-.3,.2,-.9); s.amb=.5; s.temp=288.
    def tex(s,path):
        if path not in s.tid:
            im=cv2.imread(path); assert im is not None, path
            s.tid[path]=len(s.texs); s.texs.append(im[:,:,::-1].copy())
        return s.tid[path]
    def obj(s,path):
        if path in s.cache: return s.cache[path]
        v,vt,vn,groups,cur=[],[],[],[],None; mtl={}; d=os.path.dirname(path)
        for l in open(path):
            k=l.split()
            if not k: continue
            if k[0]=='v': v.append([float(x) for x in k[1:4]])
            elif k[0]=='vt': vt.append([float(x) for x in k[1:3]])
            elif k[0]=='vn': vn.append([float(x) for x in k[1:4]])
            elif k[0]=='mtllib' and os.path.exists(os.path.join(d,k[1])):
                n=None
                for m in open(os.path.join(d,k[1])):
                    q=m.split()
                    if not q: continue
                    if q[0]=='newmtl': n=q[1]; mtl[n]=[(1,1,1),None]
                    elif q[0]=='Kd': mtl[n][0]=tuple(float(x) for x in q[1:4])
                    elif q[0]=='map_Kd': mtl[n][1]=os.path.join(d,q[1])
            elif k[0]=='usemtl': cur=(k[1],[]); groups.append(cur)
            elif k[0]=='f':
                if cur is None: cur=(None,[]); groups.append(cur)
                cur[1].append([[int(x) if x else 0 for x in c.split('/')] for c in k[1:4]])
        v=np.array(v); vt=np.array(vt) if vt else np.zeros((1,2)); vn=np.array(vn); out=[]
        for name,f in groups:
            f=np.array([[(c+[0,0])[:3] if len(c)<3 else c for c in t] for t in f])
            out.append((mtl.get(name),v[f[:,:,0]-1],vn[f[:,:,2]-1],vt[np.maximum(0,f[:,:,1]-1)]))
        s.cache[path]=out; return out
    def add(s,T,scale,P,N,U,rgb,tex,temp,shine,cast=1,alpha=1.):
        m=len(s.mats); s.mats.append((tuple(rgb),tex,temp,shine,cast,alpha)); P=P*np.asarray(scale); P=P@T[:3,:3].T+T[:3,3]; N=(N/np.asarray(scale))@T[:3,:3].T; N/=np.maximum(1e-9,np.linalg.norm(N,axis=-1,keepdims=True)); s.tris.append((P,N,U,m))
    def shape(s,g):
        k=g[0]
        if k.tag=='box':
            sz=np.array([float(x) for x in k.find('size').text.split()])/2; P,N,U=[],[],[]
            for a in range(3):
                for sg in (1,-1):
                    n=np.zeros(3); n[a]=sg; b,c=(a+1)%3,(a+2)%3; q=[]
                    for x,y in ((-1,-1),(1,-1),(1,1),(-1,1)):
                        p=np.zeros(3); p[a]=sg; p[b]=x*sg; p[c]=y; q.append(p*sz)
                    for t in ((0,1,2),(0,2,3)): P.append([q[i] for i in t]); N.append([n]*3); U.append([[0,0],[1,0],[1,1]])
            return [(None,np.array(P),np.array(N),np.array(U,float))],(1,1,1)
        if k.tag in ('cylinder','sphere'):
            r=float(k.find('radius').text); P,N=[],[]; prof=[(0,1,(0,1)),(1,1,(0,1)),(1,-1,(1,0)),(0,-1,(0,-1))]
            if k.tag=='cylinder':
                h=float(k.find('length').text)/2; segs=[((0,h),(r,h),(0,1),(0,1)),((r,h),(r,-h),(1,0),(1,0)),((r,-h),(0,-h),(0,-1),(0,-1))]
            else:
                a=np.linspace(math.pi/2,-math.pi/2,9); segs=[((r*math.cos(x),r*math.sin(x)),(r*math.cos(y),r*math.sin(y)),(math.cos(x),math.sin(x)),(math.cos(y),math.sin(y))) for x,y in zip(a,a[1:])]
            n=20
            for (r0,z0),(r1,z1),n0,n1 in segs:
                for i in range(n):
                    a,b=2*math.pi*i/n,2*math.pi*(i+1)/n; c=lambda r_,z_,t:[r_*math.cos(t),r_*math.sin(t),z_]; q=[c(r0,z0,a),c(r1,z1,a),c(r1,z1,b),c(r0,z0,b)]; m=[c(n0[0],n0[1],a),c(n1[0],n1[1],a),c(n1[0],n1[1],b),c(n0[0],n0[1],b)]
                    for t in ((0,1,2),(0,2,3)): P.append([q[j] for j in t]); N.append([m[j] for j in t])
            P=np.array(P); return [(None,P,np.array(N,float),np.zeros(P.shape[:2]+(2,)))],(1,1,1)
        if k.tag=='mesh':
            u=k.find('uri').text.replace('file://','').replace('package://uav_description',os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','uav_description')); sc=k.find('scale'); return s.obj(u),(tuple(float(x) for x in sc.text.split()) if sc is not None else (1,1,1))
        return [],(1,1,1)
    def model(s,m,T0):
        T=T0@pose(m.find('pose'))
        for l in m.findall('link'):
            Tl=T@pose(l.find('pose'))
            for v in l.findall('visual'):
                Tv=Tl@pose(v.find('pose')); mt=v.find('material'); rgb,tex,shine=None,-1,0
                if mt is not None:
                    d=mt.find('diffuse'); rgb=[float(x) for x in d.text.split()[:3]] if d is not None else (1,1,1); a=mt.find('.//albedo_map'); tex=s.tex(a.text) if a is not None else -1; sp=mt.find('specular'); shine=float(sp.text.split()[0]) if sp is not None else 0
                h=v.find('plugin/temperature'); temp=float(h.text) if h is not None else -1.
                if v.findtext('visibility_flags')=='2': shine=-1.
                alpha=1.-float(v.findtext('transparency','0'))
                cast=0 if v.findtext('cast_shadows','true')=='false' or shine<0 else 1
                parts,sc=s.shape(v.find('geometry'))
                for mm,P,N,U in parts:
                    c,t=rgb,tex
                    if c is None: c=mm[0] if mm else (.7,.7,.7); t=s.tex(mm[1]) if mm and mm[1] else -1
                    s.add(Tv,sc,P,N,U,c,t,temp,shine,cast if alpha>=1 else 0,alpha)
    def world(s,path):
        r=etree.parse(path).getroot(); w=r.find('world'); sc=w.find('scene'); s.sky=[float(x) for x in sc.find('background').text.split()[:3]]; s.amb=float(sc.find('ambient').text.split()[0]); s.sun=[float(x) for x in w.find('light/direction').text.split()]; s.temp=float(w.find('atmosphere/temperature').text)
        for m in w.findall('model'): s.model(m,np.eye(4))
        return s
    def save(s,path):
        with open(path,'wb') as f:
            f.write(struct.pack('<8f',*s.sky,*s.sun,s.amb,s.temp)); f.write(struct.pack('<i',len(s.mats)))
            for c,t,h,sh,ca,al in s.mats: f.write(struct.pack('<3fiffif',*c,t,h,sh,ca,al))
            n=sum(len(p[0]) for p in s.tris); f.write(struct.pack('<i',n))
            for P,N,U,m in s.tris:
                k=len(P); a=np.zeros(k,np.dtype([('p','<f4',9),('n','<f4',9),('u','<f4',6),('m','<i4')])); a['p']=P.reshape(k,9); a['n']=N.reshape(k,9); a['u']=U.reshape(k,6); a['m']=m; f.write(a.tobytes())
            f.write(struct.pack('<i',len(s.texs)))
            for t in s.texs: f.write(struct.pack('<2i',t.shape[1],t.shape[0])); f.write(t.tobytes())
def look(p,yaw,pitch=0.,roll=0.):
    """x 朝前的相机（和 sdf 里一样）-> 光学坐标系的旋转"""
    return rpy(roll,pitch,yaw)@np.array([[0,0,1.],[-1,0,0],[0,-1,0]])
def cam(mode,w,h,fov,p,R,out):
    f=w/2/math.tan(fov/2); return ' '.join([mode,str(w),str(h)]+['%.7g'%v for v in [f,f,w/2,h/2,*R.flatten(),*p]]+[out])
def render(scene,cams):
    subprocess.run([os.path.join(os.path.dirname(os.path.abspath(__file__)),'rast'),scene],input='\n'.join(cams)+'\n',text=True,check=True)
