#!/usr/bin/env python3
"""Generate <disable_collisions> for an SRDF by sampling random arm states (what the MoveIt Setup
Assistant does).  python scripts/gen_acm.py robot.urdf robot.srdf > pairs.xml"""
import sys, itertools, re, numpy as np
from moveit.core.robot_model import RobotModel
from moveit.core.robot_state import RobotState
from moveit.core.planning_scene import PlanningScene
from moveit.core.collision_detection import CollisionRequest, CollisionResult
urdf, srdf = sys.argv[1], sys.argv[2]
txt = open(urdf).read()
links = re.findall(r'<link name="([^"]+)"', txt)
coll_links = [l for l in links if re.search(r'<link name="%s">.*?</link>' % l, txt, re.S) and '<collision' in re.search(r'<link name="%s">(.*?)</link>' % l, txt, re.S).group(1)]
adj = {tuple(sorted(p)) for p in re.findall(r'<parent link="([^"]+)"/>\s*<child link="([^"]+)"/>', txt)}
m = RobotModel(urdf_xml_path=urdf, srdf_xml_path=srdf)
ps = PlanningScene(m); acm = ps.allowed_collision_matrix
st = RobotState(m)
N = 1500
states = []
for i in range(N):
    st.set_to_random_positions(); st.update(); states.append(RobotState(st) if False else st.get_joint_group_positions("arm").copy())
from moveit.core.collision_detection import AllowedCollisionMatrix
def collides(pair, q):
    a = AllowedCollisionMatrix(coll_links, True)
    a.set_entry(pair[0], pair[1], False)
    st.set_joint_group_positions("arm", q); st.update()
    req = CollisionRequest(); res = CollisionResult(); ps.check_self_collision(req, res, st, a); return res.collision
counts = {}; default=set()
q0 = np.zeros(5)
for k in itertools.combinations(sorted(coll_links), 2):
    if k in adj: continue
    counts[k] = sum(collides(k, q) for q in states)
    if collides(k, q0): default.add(k)
out = []
for a, b in itertools.combinations(sorted(coll_links), 2):
    k = (a, b); c = counts.get(k, 0)
    if k in adj: out.append((a, b, "Adjacent"))
    elif c == N: out.append((a, b, "Always"))
    elif c == 0: out.append((a, b, "Never"))
    elif k in default: out.append((a, b, "Default"))
    else: print("# checked pair", a, b, "collides in", c, "of", N, file=sys.stderr)
print("\n".join(f'  <disable_collisions link1="{a}" link2="{b}" reason="{r}"/>' for a, b, r in out))
