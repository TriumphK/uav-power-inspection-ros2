# feeder_exam.py 种子从 到 [位置误差 朝向误差 姿态误差]：随机的馈线灾损，按任务的过程从头看一遍（沿线 + 抵近两个方向 + 合并），和真的比
import sys,os,math,subprocess,shutil,cv2,yaml,ast,numpy as np
H=os.path.dirname(os.path.abspath(__file__)); R=os.path.join(H,'..','..')
for p in ('uav_sites','uav_perception','uav_landing','uav_simu'): sys.path.insert(0,f'{R}/{p}')
sys.path.insert(0,H)
from sdfview import look,cam,Scene
from uav_sites import load_site
from uav_simu.world_maker import make_world
from uav_perception import feeder
from uav_perception.thermal import NORMAL,UNKNOWN
from uav_perception.camera import Camera,OPTICAL,yaw_rotation,pitch_rotation
from uav_perception.inspector import Frame,Inspector
src=open(f'{R}/uav_inspection/uav_inspection/feeder_mission.py',encoding='utf-8').read(); tree=ast.parse(src)
for n in tree.body:
    if isinstance(n,ast.FunctionDef) or (isinstance(n,ast.Assign) and n.targets[0].id in ('VIEWS','ALONG')): exec(compile(ast.Module([n],[]),'m','exec'))
s0,s1=int(sys.argv[1]),int(sys.argv[2]); ep,ey,ea=[float(v) for v in sys.argv[3:6]] if len(sys.argv)>5 else (.2,1.5,.5)
S=load_site(f'{R}/uav_sites/config/feeder_10kv.yaml'); base=yaml.safe_load(open(f'{R}/uav_simu/config/feeder_10kv_scene.yaml')); rules=yaml.safe_load(open(f'{R}/uav_perception/config/feeder.yaml'))
rot=lambda y,p,r: yaw_rotation(y)@pitch_rotation(p)@np.array([[1,0,0],[0,math.cos(r),-math.sin(r)],[0,math.sin(r),math.cos(r)]])@OPTICAL
XY={k:np.array([p.x,p.y]) for k,p in S.poles.items()}
def apart(p):
    out=1e9
    for s in S.spans.values():
        a,b=XY[s.a],XY[s.b]; t=np.clip(np.dot(p-a,b-a)/np.dot(b-a,b-a),0,1); out=min(out,float(np.linalg.norm(a+t*(b-a)-p)))
    return out
def scene(rng):
    c=dict(base); poles=[str(v) for v in rng.permutation([k for k in S.poles])]; P={}; c['ground']=[float(v) for v in np.array([.36,.42,.24])*rng.uniform(.7,1.2)*rng.uniform(.9,1.1,3)]
    use=poles[:6]
    P[use[0]]={'kind':'fallen','toward':float(rng.uniform(0,360))}; P[use[1]]={'kind':'broken','at':float(rng.uniform(2,6)),'toward':float(rng.uniform(0,360))}
    P[use[2]]={'kind':'lean','angle':float(rng.uniform(7,12)),'toward':float(rng.uniform(0,360))}; P[use[3]]={'kind':'lean','angle':float(rng.uniform(12,28)),'toward':float(rng.uniform(0,360))}
    for k in use[4:6]: P[k]={'kind':'lean','angle':float(rng.uniform(.5,2.5)),'toward':float(rng.uniform(0,360))}
    bad={use[0],use[1]}; spans=[i for i,s in S.spans.items() if not {s.a,s.b}&bad]; rng.shuffle(spans); Q={}
    Q[spans[0]]={'kind':'wires','wires':sorted(int(v) for v in rng.choice(3,int(rng.integers(1,3)),replace=False)),'at':float(rng.uniform(.25,.75))}
    Q[spans[1]]={'kind':'wires','wires':[0,1,2],'at':float(rng.uniform(.25,.75))}
    Q[spans[2]]={'kind':'tree','at':float(rng.uniform(.3,.7)),'side':int(rng.choice([-1,1])),'radius':float(rng.uniform(1.8,2.8))}
    Q[spans[3]]={'kind':'sheet','at':float(rng.uniform(.25,.75)),'color':[float(v) for v in [[.1,.32,.72],[.78,.79,.8],[.7,.16,.12],[.2,.5,.35]][rng.integers(4)]],'size':[float(rng.uniform(1.6,3)),float(rng.uniform(.9,1.6))]}
    c['poles'],c['spans']=P,Q
    ks=list(XY); T=[]
    while len(T)<12:
        a=XY[ks[rng.integers(len(ks))]]+rng.uniform(-28,28,2); r=float(rng.uniform(1.6,2.8))
        if apart(a)>r+3.2: T.append([float(a[0]),float(a[1]),float(rng.uniform(5.5,9)),r])
    c['trees']=T; T=[]
    while len(T)<3:
        a=XY[ks[rng.integers(len(ks))]]+rng.uniform(-24,24,2); w=float(rng.uniform(0,360)); h=float(rng.uniform(6,8.5)); d=np.array([math.cos(math.radians(w)),math.sin(math.radians(w))])
        if min(apart(a+d*q*h) for q in (0,.5,1))>5: T.append([float(a[0]),float(a[1]),w,h,2.1])
    c['fallen_trees']=T
    c['litter']=[[float(v) for v in (XY[ks[rng.integers(len(ks))]]+rng.uniform(-9,9,2))]+[float(rng.uniform(0,180)),float(rng.uniform(1.8,3.2)),float(rng.uniform(.9,1.3)),[[.1,.32,.72],[.78,.79,.8],[.7,.16,.12],[.8,.82,.84]][rng.integers(4)]] for _ in range(6)]
    c['floods']=[[float(v) for v in (XY[ks[rng.integers(len(ks))]]+rng.uniform(-20,20,2))]+[float(rng.uniform(12,28)),float(rng.uniform(10,18))] for _ in range(2)]
    return c
def shoot(bin_,V,tag):
    L=[cam('rgb',480,360,.873,p,look(p,y,pi,ro),f'/tmp/fh{tag}_{i}.ppm') for i,(p,y,pi,ro) in enumerate(V)]
    subprocess.run([os.path.join(H,'rast'),bin_],input='\n'.join(L)+'\n',text=True,check=True,env=dict(os.environ,RAST_SHADOW='0.05'),stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    I=[]
    for i in range(len(V)): I.append(cv2.imread(f'/tmp/fh{tag}_{i}.ppm')); os.remove(f'/tmp/fh{tag}_{i}.ppm')
    return I
class Msg:                                          # 代替 InspectionResult，给 feeder.unpack 用
    def __init__(self,f): self.detail=f.detail; self.kind=f.kind; self.item=f.item; self.level=f.level; self.text=f.text; self.confidence=f.confidence
looks_={}; tot=dict(n=0,first=0,hit=0,type=0,wrong=0,far=0); leans=[]; dirs=[]; wrongs=[]
for seed in range(s0,s1):
    rng=np.random.default_rng(seed+500); c=scene(rng); W=f'/tmp/w_fh'; W=f'/tmp/w_fh{seed}'; shutil.rmtree(W,ignore_errors=True); os.makedirs(W); f_=f'/tmp/fh_{seed}.yaml'; yaml.safe_dump(c,open(f_,'w'))
    make_world(S,f_,W,R+'/uav_simu/meshes'); Scene().world(W+'/world.sdf').save(W+'/scene.bin'); truth=yaml.safe_load(open(W+'/truth.yaml')); D={d['item']:d for d in truth['damage']}
    ins=Inspector(S,f'{R}/uav_perception'); P,N=feeder.PoleNet(ins.model('pole.onnx')),feeder.WireNet(ins.model('wire.onnx')); allf={}; seen=set()
    for j,leg in enumerate(S.legs(3)):
        way,pitch=S.path(leg,S.patrol['height']+S.patrol['step']*(j%3)); pts=[np.array(p) for p,_ in way]; yaws=[y for _,y in way]; V=[]
        for a,b,ya,yb in zip(pts,pts[1:],yaws,yaws[1:]):
            d=np.linalg.norm(b-a); m=max(1,int(d/1.25))
            for i in range(m):
                t=i/m; dy=math.remainder(yb-ya,2*math.pi); roll,pp=np.radians(rng.normal(0,.4,2)); V.append((a+(b-a)*t,ya+dy*min(1.,t*d/6.),pitch+pp,roll))
        I=shoot(W+'/scene.bin',V,seed); sc=feeder.FeederScan(S,P,N,rules,leg); bp=rng.normal(0,ep,3); by=math.radians(rng.normal(0,ey))
        for im,(p,y,pi,ro) in zip(I,V):
            r_,p_=np.radians(rng.normal(0,ea,2)); k=Camera.from_fov(480,360,.873); k.t=p+bp+rng.normal(0,.03,3); k.r=rot(y+by,pi+p_,ro+r_); sc.add(Frame(im,k))
        f,se=sc.finish(); seen|=set(se)
        for d in D:
            if D[d]['kind']=='wires' and d in sc.wires and not any(x['item']==d for x in f): print('   线：',d,{i:tuple(np.round(np.mean(v,0)[[3,4,5]],2)) for i,v in sorted(sc.wires[d].items())},'次数',[len(v) for v in sc.wires[d].values()],d in se)
        for x in f:
            q=(x['item'],x['kind'])
            if q not in allf or allf[q]['chance']<x['chance']: allf[q]=x
    # 和真的任务一样：每条结论先变成消息再读回来
    first={q:dict(feeder.unpack(Msg(type('F',(),dict(detail=feeder.pack(x),kind=x['kind'],item=x['item'],level=x['level'],text=x['text'],confidence=x['chance']))))) for q,x in allf.items()}
    for n in S.poles:                               # 一基杆子只留把握最大的一条
        ks=sorted((q for q in first if q[0]==n),key=lambda q:first[q]['chance'])
        for q in ks[:-1]: del first[q]
    GONE=('fallen','broken','missing'); final=[]
    def missing():                                  # 没看清的杆子和档；倒了的杆子两边的导线不算，抵近看过的听抵近的
        last={i:m['kind'] for i,x,m in final if i in S.poles and m}; down={n for n in S.poles if (last[n] in GONE if n in last else any((n,k) in first for k in GONE))}; told={i for i,_,_ in final}
        return [n for n in S.poles if n not in seen and n not in down and n not in told]+[s.id for s in S.spans.values() if s.id not in seen and s.id not in told and not {s.a,s.b}&down and not any(i==s.id for i,_ in first)]
    def tops(i):
        if i in S.poles: return []
        o=[]; last={i:m for i,x,m in final if m and m['kind']=='lean'}
        for n_ in (S.spans[i].a,S.spans[i].b):
            t=last[n_]['top'] if n_ in last else first[n_,'lean']['top'] if (n_,'lean') in first else (0,0,S.height); o+=[t[0],t[1],t[2]-S.height]
        return o if any(o) else []
    def closeup(jobs):
        V=[]
        for i,x in jobs:
            at=x['at'] if x and x['kind'] in ('tree','sheet','wires') else None; side=['right','left'][int(rng.integers(2))]
            for turn in (VIEWS if i in S.poles else ALONG)[side]:
                p,y,pi=S.view_of(i,turn,at)
                for _ in range(3): V.append((np.array(p)+rng.normal(0,.08,3),y+math.radians(rng.normal(0,.5)),pi,math.radians(rng.normal(0,.4))))
        I=shoot(W+'/scene.bin',V,seed); out=[]
        for n,(i,x) in enumerate(jobs):
            good=[]
            for v in (0,1):
                e=(rng.normal(0,ep,3),math.radians(rng.normal(0,ey)),*np.radians(rng.normal(0,ea,2))); F=[]
                for q in range(6*n+3*v,6*n+3*v+3):
                    p,y,pi,r=V[q]; k=Camera.from_fov(480,360,.873); k.t=p+e[0]; k.r=rot(y+e[1],pi+e[2],r+e[3]); F.append(Frame(I[q],k))
                good+=[feeder.unpack(Msg(f)) for f in ins.close_feeder(F,i,tops(i)) if f.level!=UNKNOWN]
            if i in D and D[i]['kind']=='wires' and not any(g['kind']=='wires' for g in good): print('   抵近：',i,[(g['kind'],round(g['chance'],2),g['text']) for g in good],tops(i),x and round(x['at']))
            looks_[i]=[(g['kind'],round(g['lean'],1),round(g['toward']),round(g['chance'],2)) for g in good]
            out.append((i,x,(merge_pole(good,x,rules) if i in S.poles else merge_span(good,x)) if good else x))
        return out
    miss=missing(); final=closeup([(i,x) for (i,_),x in first.items()]+[(i,None) for i in miss])
    late=missing()                                  # 沿线看着像倒了、抵近看没有倒的：它两边的导线补上
    if late: final+=closeup([(i,None) for i in late]); miss+=late
    miss=[i for i in miss if not any(i==j and m for j,_,m in final)]
    got={}
    for i,x,m in final:
        if m and m['kind']: got.setdefault(i,[]).append(m)
    tot['n']+=len(D); tot['first']+=sum(any(i==d for i,_ in first) for d in D); tot['hit']+=sum(d in got for d in D); tot['type']+=sum(any(m['kind']==D[d]['kind'] for m in got.get(d,[])) for d in D)
    fell={d for d in D if D[d]['kind'] in GONE}; hang=lambda i,m: m['kind']=='wires' and bool({S.spans[i].a,S.spans[i].b}&fell)       # 杆子真的倒了，旁边那一档的线也真的落地了，不算误报
    fp=[(i,m['kind'],round(m['chance'],2)) for i,M in got.items() for m in M if i not in D and not hang(i,m)]; tot['wrong']+=len(fp); tot['far']+=sum(i not in D for i,_ in first); lost=[(d,D[d]['kind'],[(k,round(x['chance'],2)) for (i,k),x in first.items() if i==d]) for d in D if d not in got]; other=[(d,D[d]['kind'],[m['kind'] for m in got[d]]) for d in D if d in got and not any(m['kind']==D[d]['kind'] for m in got[d])]
    for d in D:
        for m in got.get(d,[]):
            if D[d]['kind']=='lean' and m['kind']=='lean' and abs(m['lean']-c['poles'][d]['angle'])>1.5: print('   歪：',d,'真',round(c['poles'][d]['angle'],1),round(c['poles'][d]['toward']),'报',round(m['lean'],1),round(m['toward']),'沿线',[(round(x['lean'],1),round(x['toward']),round(x['chance'],2)) for (i,_),x in first.items() if i==d],'抵近',[g_ for g_ in looks_.get(d,[])])
            if D[d]['kind']=='lean' and m['kind']=='lean': leans.append(m['lean']-c['poles'][d]['angle']); dirs.append(abs(math.remainder(m['toward']-c['poles'][d]['toward'],360)))
    print(f'{seed}：{len(D)} 处，沿线看出 {sum(any(i==d for i,_ in first) for d in D)}，最后报出 {sum(d in got for d in D)}；漏 {lost}；类型不对 {other}；误报 {fp}（沿线多报 {[(i,k) for i,k in first if i not in D]}）；没看清 {miss}',flush=True)
print(tot); print('歪杆角度差：平均 %.2f 最大 %.2f；方向差：平均 %.1f 最大 %.1f'%(np.mean(np.abs(leans)),np.max(np.abs(leans)),np.mean(dirs),np.max(dirs)) if leans else '')
