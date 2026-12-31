# rand_storage.py 种子 输出.yaml：随机的储能站情况。打印风往哪边吹
import sys,os,math,yaml,numpy as np
H=os.path.dirname(os.path.abspath(__file__)); R=os.path.join(H,'..','..'); sys.path.insert(0,f'{R}/uav_sites')
from uav_sites import load_site
S=load_site(f'{R}/uav_sites/config/storage_station.yaml'); c=yaml.safe_load(open(f'{R}/uav_simu/config/storage_station_scene.yaml')); k=int(sys.argv[1]); rng=np.random.default_rng(k+300); r1=lambda v: float(np.round(v,1))
T=r1(rng.uniform(8,32)); c['ambient']=T; c['usual']={'skin':r1(T+rng.uniform(2,5)),'cooling':r1(T+rng.uniform(12,18)),'inverter':r1(T+rng.uniform(8,13)),'transformer':r1(T+rng.uniform(22,30)),'switchgear':r1(T+rng.uniform(2,5))}
cab=[u for u in S.units if S.units[u].kind=='cabin']; skid=[u for u in S.units if S.units[u].kind=='skid']; order=[str(v) for v in rng.permutation(cab)]; face=lambda u: f'{u}-{["south","north"][int(rng.integers(2))]}'
H={}; toward=r1(rng.uniform(0,360)); fire=order[0] if k%4 else None
spot=lambda: [r1(rng.uniform(-2.0,2.0)),r1(rng.uniform(1.2,2.3))]
if fire: H[face(fire)]={'hot':r1(T+rng.uniform(45,70)),'at':spot()}; c['smoke']={'unit':fire,'from':[r1(rng.uniform(-2,2)),r1(rng.uniform(-.8,.8)),2.9],'toward':toward}
else: c.pop('smoke',None)
H[face(order[1])]={'hot':r1(c['usual']['skin']+rng.uniform(9,26)),'at':spot()}
H[face(order[2])]={'hot':r1(c['usual']['skin']+rng.uniform(9,26)),'at':spot()}
s=skid[int(rng.integers(len(skid)))]; H[f'{s}-inverter']={'hot':r1(c['usual']['inverter']+rng.uniform(13,45)),'at':[r1(rng.uniform(-.6,.6)),r1(rng.uniform(1,2))]}
c['hot']=H; c['stopped']=[order[3]]; d=[str(v) for v in rng.choice([n for n in S.doors if n.split('-')[0] in order[4:]],2,replace=False)]; c['open']={n:r1(rng.uniform(30,115)) for n in d}
boxes=[(u.x,u.y) for u in S.units.values()]; P=[]
while len(P)<3:
    x,y=rng.uniform(0,62),rng.uniform(8,40)
    if all(abs(x-a)>4.6 or abs(y-b)>2.6 for a,b in boxes): P.append({'position':[r1(x),r1(y)],'yaw':r1(rng.uniform(0,360))})
c['people']=P; yaml.safe_dump(c,open(sys.argv[2],'w'),allow_unicode=True); print(toward)
if '-v' in sys.argv: print(c)
