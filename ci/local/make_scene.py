# make_scene.py 站点名 [场景.yaml]：生成场景，转成 rast 用的，放在 /tmp/w_站点名
import sys,os,shutil
H=os.path.dirname(os.path.abspath(__file__)); R=os.path.join(H,'..','..')
for p in ('uav_sites','uav_simu','uav_landing','uav_perception'): sys.path.insert(0,f'{R}/{p}')
from uav_sites import load_site
from uav_simu.world_maker import make_world
n=sys.argv[1]; W=f'/tmp/w_{n}'; shutil.rmtree(W,ignore_errors=True); os.makedirs(W)
make_world(load_site(f'{R}/uav_sites/config/{n}.yaml'),sys.argv[2] if len(sys.argv)>2 else f'{R}/uav_simu/config/{n}_scene.yaml',W,R+'/uav_simu/meshes')
sys.path.insert(0,H); from sdfview import Scene
S=Scene().world(W+'/world.sdf'); S.save(W+'/scene.bin'); print(sum(len(p[0]) for p in S.tris),'个三角形')
