"""A* and relative maneuvers for the six-junction, four-terminal test map."""
import heapq, math

def plan(cfg, start, goal):
    nodes=cfg['nodes']; stations=cfg['marker_ids']
    if start not in stations or goal not in stations or start==goal: raise ValueError('Select two different terminal stations')
    adj={n:[] for n in nodes}
    def dist(a,b): return math.dist(nodes[a],nodes[b])
    for a,b in cfg['edges']:
        adj[a].append(b); adj[b].append(a)
    # Euclidean distance is both the edge cost and an admissible heuristic for this map.
    q=[(dist(start,goal),0,start,[start])]; best={start:0}
    while q:
        _,g,u,path=heapq.heappop(q)
        if g>best[u]: continue
        if u==goal: break
        for v in adj[u]:
            ng=g+dist(u,v)
            if ng<best.get(v,math.inf):
                best[v]=ng;heapq.heappush(q,(ng+dist(v,goal),ng,v,path+[v]))
    else: raise ValueError('No route')
    # Only intermediate nodes consume L/R/S commands; station turnaround is handled by the firmware.
    steps=[]
    for a,b,c in zip(path,path[1:],path[2:]):
        # Map y increases downward; positive cross product is a right turn.
        ux,uy=[nodes[b][i]-nodes[a][i] for i in range(2)];vx,vy=[nodes[c][i]-nodes[b][i] for i in range(2)]
        angle=math.degrees(math.atan2(ux*vy-uy*vx,ux*vx+uy*vy))
        if abs(angle)>135: raise ValueError('U-turn unsupported in this test')
        cmd='S' if abs(angle)<45 else 'R' if angle>0 else 'L'
        steps.append({'node':b,'command':cmd,'next':c})
    return {'path':path,'steps':steps,'sequence':''.join(s['command'] for s in steps),'distance_cm':round(g,1),'marker':stations[goal]}
