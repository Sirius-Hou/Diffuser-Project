import json,glob,os,collections,numpy as np,subprocess,io
from math import comb
from experiments.common import maze_utils as mu
R='experiments/blocked/results/'
M=["############","#OOOO#OOOOO#","#O##O#O#O#O#","#OOOOOO#OOO#","#O####O###O#","#OO#O#OOOOO#","##O#O#O#O###","#OO#OOO#OGO#","############"]
maze=np.array([[10 if c=='#' else 11 for c in r] for r in M])
def ld(d):return {r['seed']:(r,f) for f in glob.glob(R+d+'/episodes/seed*.json') for r in [json.load(open(f))]}
def mc(a,b):
    n=a+b;return min(1,2*sum(comb(n,i) for i in range(min(a,b)+1))/2**n) if n else 1
print('## confirm'); diffs=[];cl=collections.defaultdict(list)
for c in('confirm','confirm2'):
    sc={s['seed']:s for s in json.load(open(R+c+'/scenarios.json'))['scenarios']}
    ds=[d for d in os.listdir(R+c) if os.path.isdir(R+c+'/'+d)];print(c,ds)
    A=ld(c+'/b2_er');B=ld(c+'/B2')
    for s in sorted(A):
        a,b=A[s][0],B[s][0]
        if a['excluded_reason'] or b['excluded_reason']: continue
        f=B[s][1][:-5]+'.npz'; pos=None
        if os.path.exists(f): pos=np.load(f)['rollout_xy'][sc[s]['obstacle']['t_appear']]
        left=len(mu.bfs_path(maze,mu.xy_to_cell(pos),tuple(sc[s]['goal_cell']),[tuple(sc[s]['obstacle']['cell'])]) or [0]*99)-1 if pos is not None else None
        diffs.append((left,int(a['success'])-int(b['success']),tuple(sc[s]['obstacle']['cell'])))
print('have pos',sum(d[0] is not None for d in diffs),len(diffs))
W=[d for d in diffs if d[0] is not None and d[0]<=15];x=sum(d[1]==1 for d in W);y=sum(d[1]==-1 for d in W);print('within n',len(W),'disc',x,y,'p',mc(x,y))
for d in W: cl[d[2]].append(d[1])
v=[sum(q) for q in cl.values()];print('blocked cells',len(v),'largest clusters',sorted(map(len,cl.values()))[-6:],'cluster net',sorted(v))
rng=np.random.default_rng(0);v=np.array(v);o=abs(v.sum());perm=np.abs((rng.choice([-1,1],(200000,len(v)))*v).sum(1));print('cluster sign-flip p',(perm>=o).mean())
print('## main clusters');sc={s['seed']:s for s in json.load(open(R+'main/scenarios.json'))['scenarios']}
B2=ld('main/B2');J=ld('main_junctions/ours');drop={1005,1007,1013,1039};L=[s for s in sc if s not in drop and sc[s]['detour_cells']>sc[s]['base_cells']]
cl=collections.defaultdict(int)
for s in L: cl[tuple(sc[s]['obstacle']['cell'])]+=int(J[s][0]['success'])-int(B2[s][0]['success'])
v=np.array(list(cl.values()));print(dict(cl));perm=np.abs((rng.choice([-1,1],(200000,len(v)))*v).sum(1));print('cluster p',(perm>=abs(v.sum())).mean())
print('## B2 adopted plans through walls (longer, B2 failures)')
for s in L:
    r,f=B2[s]
    z=np.load(f[:-5]+'.npz');k=sorted([a for a in z.files if a.startswith('plan') and a[4:].isdigit()],key=lambda a:int(a[4:]))
    w=[mu.count_points_in_wall(maze,z[a][:,:2]) for a in k]
    ev=[e['n_clear'] for e in r['events'] if e['event']=='replan']
    if not r['success']: print(s,r['failure_reason'],'wallpts per plan',w,'n_clear',ev)
print('success B2 wall plans',sum(any(mu.count_points_in_wall(maze,np.load(B2[s][1][:-5]+'.npz')[a][:,:2])>5 for a in np.load(B2[s][1][:-5]+'.npz').files if a.startswith('plan') and a[4:].isdigit() and a!='plan0') for s in L if B2[s][0]['success']))
