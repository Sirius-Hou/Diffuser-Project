import json,glob,numpy as np,collections
from experiments.common import maze_utils as mu
M=["############","#OOOO#OOOOO#","#O##O#O#O#O#","#OOOOOO#OOO#","#O####O###O#","#OO#O#OOOOO#","##O#O#O#O###","#OO#OOO#OGO#","############"]
maze=np.array([[10 if c=='#' else 11 for c in r] for r in M]);R='experiments/blocked/results/'
drop={1005,1007,1013,1039}
for d in('main/B2','main/B1','main_junctions/ours','main/ours','main_lag_ours/ours','main_mps_b2/B2','main_mps_er/b2_er','confirm/B2','confirm2/B2','confirm/b2_er','confirm2/b2_er','full_fresh/B2','full_fresh_lag/B2'):
    tab=collections.Counter();n=0
    for f in sorted(glob.glob(R+d+'/episodes/seed*.json')):
        r=json.load(open(f))
        if r['seed'] in drop or r.get('excluded_reason'): continue
        n+=1
        try: z=np.load(f[:-5]+'.npz')
        except Exception: tab['nonpz']+=1;continue
        k=sorted([a for a in z.files if a.startswith('plan') and a[4:].isdigit()],key=lambda a:int(a[4:]))
        last=mu.count_points_in_wall(maze,z[k[-1]][:,:2])>5 if len(k)>1 else False
        # was a goal replan accepted as clear although it is through a wall?
        rp=[e for e in r['events'] if e['event'] in('replan','leg_plan')]
        fake=any(e['event']=='replan' and e['n_clear']>0 and e['n']>1 and mu.count_points_in_wall(maze,z[a][:,:2])>5 for e,a in zip(rp,k[1:])) if len(rp)==len(k)-1 else None
        st='ok' if r['success'] else r['failure_reason'];tab[(st,'accepted_wall_plan' if fake else ('?' if fake is None else '-'))]+=1
    print(d,n,dict(tab))
