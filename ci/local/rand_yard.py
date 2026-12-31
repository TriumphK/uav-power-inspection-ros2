# rand_yard.py 种子 输出.yaml：随机的变电站情况
import sys,os,math,yaml,numpy as np
H=os.path.dirname(os.path.abspath(__file__)); R=os.path.join(H,'..','..'); sys.path.insert(0,f'{R}/uav_sites')
from uav_sites import load_site
S=load_site(f'{R}/uav_sites/config/substation_110kv.yaml'); c=yaml.safe_load(open(f'{R}/uav_simu/config/substation_110kv_scene.yaml')); rng=np.random.default_rng(int(sys.argv[1])+900)
J=[k for k in S.joints]; pick=lambda L,n:[str(v) for v in rng.choice(L,n,replace=False)]
c['load']={b:float(np.round(rng.uniform(27,40),1)) for b in S.bays}; c['ambient']=float(np.round(rng.uniform(8,30),1)); up=c['ambient']-22.0; c['load']={b:v+up for b,v in c['load'].items()}
three={}; hot={}
for j in pick(J,14):
    g=tuple(sorted(S.three(j)))
    if g in three or len(hot)>=5: continue                      # 一组三相只热一相
    three[g]=1; hot[j]=float(np.round(c['ambient']+rng.uniform(26,95),1))
c['hot']=hot
sw=[k for k in S.joints if S.devices[S.joints[k].device].kind=='switch']; print('刀闸',len(sw),sw[:4]) if '-v' in sys.argv else None
c['switches']={k:[float(np.round(a,1)),float(np.round(a+rng.uniform(-2.5,2.5),1))] for k,a in zip(pick(sw,2),(rng.uniform(12,30),rng.uniform(30,80)))}
c['breakers']={k:('closed' if S.expected[k]=='open' else 'open') for k in pick([k for k in S.expected if S.devices[k].kind=='breaker'],1)}
M={}
for i,m in S.meters.items():
    d=m.device
    if m.kind=='sf6': M[i]=float(np.round(rng.uniform(.57,.64),3))
    if m.kind=='leak': M[i]=float(np.round(S.data['leak'][d][['A','B','C'].index(m.phase)]*rng.uniform(.93,1.12),3))
    if m.kind=='oil': M[i]=float(np.round(rng.uniform(40,80),1))
for i,m in S.meters.items():
    if m.kind=='level': o=M[f'{m.device}-oil']; M[i]=float(np.round(4+.055*(o-20)+rng.uniform(-.6,.6),2))
sf=[i for i,m in S.meters.items() if m.kind=='sf6']; lk=[i for i,m in S.meters.items() if m.kind=='leak']; ol=[i for i,m in S.meters.items() if m.kind=='oil']; lv=[i for i,m in S.meters.items() if m.kind=='level']
a,b=pick(sf,2); M[a]=float(np.round(rng.uniform(.51,.54),3)); M[b]=float(np.round(rng.uniform(.40,.49),3))
a,b=pick(lk,2); M[a]=float(np.round(M[a]*rng.uniform(1.35,1.8),3)); M[b]=float(np.round(M[b]*rng.uniform(2.3,3.2),3))
a=pick(ol,1)[0]; M[a]=float(np.round(rng.uniform(87,108),1)); d=a[:-4]; M[f'{d}-level']=float(np.round(4+.055*(M[a]-20)+rng.uniform(-.6,.6),2))
b=[x for x in lv if not x.startswith(d)][0]; M[b]=float(np.round(np.clip(M[b]+rng.choice([-1,1])*rng.uniform(1.4,3.2),.4,9.6),2))
c['meters']=M; yaml.safe_dump(c,open(sys.argv[2],'w'),allow_unicode=True)
if '-v' in sys.argv: print(hot,c['switches'],c['breakers'],M)
