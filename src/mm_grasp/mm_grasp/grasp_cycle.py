import os
import re
import time
import ast
import signal
import subprocess as sp
import xml.etree.ElementTree as ET

from pathlib import Path

import numpy as np
import rclpy

from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.srv import GetParameters
from controller_manager_msgs.srv import ListControllers
from control_msgs.action import GripperCommand
from moveit_msgs.action import ExecuteTrajectory

from moveit_msgs.srv import (
    GetPlanningScene,
    GetStateValidity,
    GetPositionFK,
    ApplyPlanningScene
)

from moveit_msgs.msg import (
    CollisionObject,
    AttachedCollisionObject,
    RobotTrajectory
)

from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint
from mm_grasp.move_to_pose import MoveItTest, JOINTS

W = "/world/test_room"

O = -1.130
G = -1.1695

PADS = {"llink2","rlink2"}

L = np.array([
    -.0028272,
    -1.2495865,
    -.8112444,
    -.4543668,
    .0007864
])

H = L + [
    -.00000074994,
    .0389487541,
    -.0123449575,
    -.0266037966,
    0
]

bend = np.array([
    2e-10,
    .0011960818,
    -.0025674202,
    .0013713384,
    0
])

floor_id = "grasp_floor_patch"
block_id = "grasp_block"

def need(ok,why):
    if not ok:
        raise RuntimeError(str(why))

def read(args,pat):
    for _ in range(3):
        try:
            s = sp.check_output(
                ["ign",*args],
                text=True,
                timeout=16,
                stderr=sp.STDOUT
            )
            if re.search(pat,s):
                return s
        except sp.SubprocessError:
            pass
        time.sleep(.5)
    raise RuntimeError(("read failed",args))

def control(k):

    req = "pause: true" + (
        f" multi_step: {k}" if k else ""
    )

    try:

        r = sp.run([
            "ign", "service",
            "-s", W + "/control",
            "--reqtype",
            "ignition.msgs.WorldControl",
            "--reptype",
            "ignition.msgs.Boolean",
            "--timeout", "6000",
            "--req", req
        ],
            text=True,
            capture_output=True,
            timeout=12
        )

    except sp.TimeoutExpired:

        if not k:
            raise

        print(
            "ACK TIMEOUT | process | NO RESEND",
            k
        )

        return False

    msg = (
        r.stdout + "\n" + r.stderr
    ).strip()

    if k and msg == "Service call timed out":

        print(
            "ACK TIMEOUT | service | NO RESEND",
            k
        )

        return False

    need(
        r.returncode == 0
        and r.stdout.strip() == "data: true",
        (
            "Control rejected or unknown",
            k,
            r.returncode,
            msg[:200]
        )
    )

    return True


def paused(target=None):

    end = time.monotonic() + (
        60 if target is not None else 10
    )

    last = i if target is not None else None

    while time.monotonic() < end:

        s = read([
            "topic", "-e",
            "-t", W + "/stats",
            "-n", "1"
        ], r"iterations:\s*\d+")

        j = int(
            re.search(
                r"iterations:\s*(\d+)",
                s
            )[1]
        )

        if target is not None:

            need(
                last <= j <= target,
                (
                    "Clock mismatch",
                    last,
                    j,
                    target
                )
            )

        last = j

        if time.monotonic() >= end:
            break

        if (
            "paused: true" in s
            and (
                target is None
                or j == target
            )
        ):
            return j

        time.sleep(.2)

    raise RuntimeError((
        "Pause not verified",
        last,
        target
    ))


def step(k):

    global i

    need(
        k > 0 and paused() == i,
        "World changed"
    )

    target = i + k

    ack = control(k)

    paused(target)

    if not ack:

        time.sleep(.25)

        need(
            paused() == target,
            "Unstable after timeout"
        )

        print(
            "STEP VERIFIED BY STATS",
            i,
            "->",
            target
        )

    i = target


def pose(s):
    m = re.search(
        r"- Pose\s*\[ XYZ[^\n]*\n"
        r"\s*\[([^\]]+)\]\s*\[([^\]]+)\]",
        s
    )

    need(m,"pose format")

    v = np.fromstring(
        " ".join(m.groups()).replace("|"," "),
        sep=" "
    )

    need(
        len(v)==6 and np.isfinite(v).all(),
        "pose"
    )

    a,b,c = np.cos(v[3:])
    d,e,f = np.sin(v[3:])

    return v[:3]*1000,np.array([
        [b*c,c*e*d-f*a,c*e*a+f*d],
        [b*f,f*e*d+c*a,f*e*a-c*d],
        [-e,b*d,b*a]
    ])

def measure(g,block=True):
    global base,B

    s = read(
        ["model","-m","mm_robot"],
        r"- Name:\s*link5\b"
    )

    need("[test_room]" in s,"wrong world")

    base,B = pose(s)

    links = {}

    for part in re.split(
        r"- Link\s+\[\d+\]",s
    )[1:]:
        k = re.search(
            r"- Name:\s*(\S+)",part
        )[1]

        if k in ("link5","llink1","rlink1"):
            links[k] = pose(part)

    t,F = links["link5"]

    ee = base+B@(t+90*F[:,1])

    def yaw(k):
        M = F.T@links[k][1]
        return np.arctan2(M[1,0],M[0,0])

    actual = np.array([
        .42401-yaw("rlink1"),
        yaw("llink1")-2.7292
    ])

    need(
        max(abs(actual-g))<.0003,
        ("gripper",actual)
    )

    if not block:
        return ee

    s = read(
        ["model","-m",block_id,"--pose"],
        r"- Name:\s*grasp_block\b"
    )

    need(
        "[test_room]" in s and paused()==i,
        "world changed"
    )

    p,R = pose(s)
    p += 20*R[:,2]

    bottom = p[2]-abs(R[2])@[12.5,12.5,20.]

    return ee,p,R,bottom

def client(cls,name):
    c = n.create_client(cls,name)
    need(
        c.wait_for_service(timeout_sec=10.),
        name
    )
    return c

def verify():
    s = read([
        "service",
        "-s",W+"/generate_world_sdf",
        "--reqtype",
        "ignition.msgs.SdfGeneratorConfig",
        "--reptype","ignition.msgs.StringMsg",
        "--timeout","10000",
        "--req",
        "global_entity_gen_config { "
        "expand_include_tags { data: true } }"
    ],r'data:\s*"')

    raw = ast.literal_eval(
        re.search(
            r'data:\s*(".*")',s,re.S
        )[1]
    )

    w = ET.fromstring(raw).find(".//world")

    need(
        w.get("name")=="test_room"
        and float(
            w.findtext("physics/max_step_size")
        )==.001,
        "world/step"
    )

    need(
        w.find("model[@name='grasp_block']")
        is None,
        "old block"
    )

    c = client(
        GetParameters,
        "/move_group/get_parameters"
    )

    u = ET.fromstring(
        n.call(
            c,
            GetParameters.Request(
                names=["robot_description"]
            )
        ).values[0].string_value
    )

    for k,y in [
        ("llink2",-.01089795),
        ("rlink2",.01132094)
    ]:
        for root in (
            w.find("model[@name='mm_robot']"),
            u
        ):
            link = root.find(f"link[@name='{k}']")

            need(
                len(link.findall("collision"))==2
                and k+"_back.stl"
                in ET.tostring(
                    link,encoding="unicode"
                ),
                k
            )

            pad = next(
                c for c in link.findall("collision")
                if c.find("geometry/box") is not None
            )

            b = pad.find("geometry/box")

            dims = (
                b.get("size")
                or b.findtext("size")
            )

            xyz = (
                pad.findtext("pose")
                or pad.find("origin").get("xyz")
            )

            need(
                np.allclose(
                    np.fromstring(dims,sep=" "),
                    [.0185,.0018,.006]
                ),
                "pad size"
            )

            need(
                np.allclose(
                    np.fromstring(xyz,sep=" ")[:3],
                    [.04045,y,-.0015],
                    atol=2e-6
                ),
                "pad pose"
            )

    print("GAZEBO + MOVEIT PADS OK")

def guard(q,g):

    cs = {
        c.name:c.state
        for c in n.call(
            cm,ListControllers.Request()
        ).controller
    }

    need(
        all(
            cs.get(k)=="active"
            for k in (
                "dofbot_arm_controller",
                "gripper_controller"
            )
        ),
        cs
    )

    r = GetPlanningScene.Request()
    r.components.components = 22

    a = n.call(n.scene_client,r).scene

    names = {
        o.id for o in a.world.collision_objects
    }

    need(
        names==expected
        and not a.robot_state.attached_collision_objects,
        ("scene",names)
    )

    j = a.robot_state.joint_state
    d = dict(zip(j.name,j.position))

    actual = np.array([
        d[x] for x in JOINTS+["gripper_joint"]
    ])

    need(
        max(abs(actual-np.r_[q,g]))<.00045,
        ("joints",actual)
    )

    need(paused()==i,"not paused")

    return actual

def box(name,p,R,size=(.025,.025,.04)):

    o = CollisionObject()

    o.id = name
    o.header.frame_id = "base_footprint"
    o.pose.orientation.w = 1.

    u = Pose()

    (
        u.position.x,
        u.position.y,
        u.position.z
    ) = (B.T@(p-base)/1000).tolist()

    M = B.T@R

    h = u.orientation
    h.w = float(np.sqrt(1+np.trace(M))/2)

    need(h.w>.98,"rotation")

    h.x,h.y,h.z = (
        (M-M.T)[[2,0,1],[1,2,0]]/(4*h.w)
    ).tolist()

    o.primitives = [
        SolidPrimitive(
            type=1,
            dimensions=list(size)
        )
    ]

    o.primitive_poses = [u]

    return o

def sync(p=None,R=None):

    r = ApplyPlanningScene.Request()

    r.scene.is_diff = True
    r.scene.robot_state.is_diff = True

    objs = [
        box(
            floor_id,
            np.array([355.,0.,-10.]),
            np.eye(3),
            (.30,.30,.02)
        )
    ]

    if p is not None:
        objs.append(box(block_id,p,R))

    r.scene.world.collision_objects = objs

    need(n.call(ap,r).success,"scene sync")

    expected.update(o.id for o in objs)


def check(q,g,touch=False,dz=None,corrected=False):

    hits = set()

    support = False

    for group in ("dofbot_arm","gripper"):

        r = GetStateValidity.Request()

        r.group_name = group

        st = r.robot_state
        st.is_diff = True

        st.joint_state.name = (
            JOINTS+["gripper_joint"]
        )

        st.joint_state.position = (
            q.tolist()+[float(g)]
        )

        if dz is not None:

            a = AttachedCollisionObject()

            a.link_name = "ee_link"

            a.object = box(
                "probe",
                closed+[0,0,dz],
                rot
            )

            st.attached_collision_objects = [a]

        ans = n.call(n.valid_client,r)

        need(
            ans.valid or ans.contacts,
            "invalid state"
        )

        for c in ans.contacts:

            pair = {
                c.contact_body_1,
                c.contact_body_2
            }

            if (
                dz is not None
                and pair=={"probe",block_id}
            ):
                continue

            if (
                dz is not None
                and pair=={"probe",floor_id}
            ):

                depth = 1000*abs(c.depth)

                gap = bottom0+dz

                print(
                    "FLOOR dz/gap/depth mm",
                    np.round([dz,gap,depth],6)
                )

                need(
                    not corrected
                    and dz<=.05
                    and -.02<=gap<=0
                    and depth<=.02
                    and abs(depth+gap)<=.005,
                    "floor conflict"
                )

                support = True

                continue

            need(
                touch
                and pair & PADS
                and pair & {block_id,"probe"},
                pair
            )

            if block_id in pair:
                hits |= pair & PADS

    if support:

        print("INITIAL SUPPORT RECHECK")

        check(
            q,g,True,
            dz-bottom0,
            True
        )

    return hits

def path(start,end,T,up=False):

    tr = RobotTrajectory()

    tr.joint_trajectory.joint_names = JOINTS

    for j in range(10*T+1):

        t = j/(10*T)

        s = t*t*(3-2*t)

        k = bend if T==4 else np.zeros(5)

        q = (
            start+s*(end-start)
            +s*(1-s)*k
        )

        v = (
            (end-start+(1-2*s)*k)
            *6*t*(1-t)/T
        )

        if T==4:

            r = GetPositionFK.Request()

            r.header.frame_id = "base_footprint"

            r.fk_link_names = ["ee_link"]

            r.robot_state.is_diff = True

            r.robot_state.joint_state.name = JOINTS

            r.robot_state.joint_state.position = (
                q.tolist()
            )

            f = n.call(fc,r)

            need(f.error_code.val==1,"FK")

            p = f.pose_stamped[0].pose.position

            xyz = base+B@(
                1000*np.array([p.x,p.y,p.z])
            )

            need(
                np.linalg.norm(
                    xyz-top+
                    [0,0,5*(1-s if up else s)]
                )<.1,
                "vertical path"
            )

        if up and j in (1,2,3,20,40):

            print(
                "LIFT / predicted bottom mm",
                round(5*s,5),
                round(bottom0+5*s,5)
            )

        check(
            q,
            G if up else O,
            up,
            5*s if up and j else None
        )

        pt = JointTrajectoryPoint(
            positions=q.tolist(),
            velocities=v.tolist()
        )

        pt.time_from_start.sec = j//10

        pt.time_from_start.nanosec = (
            j%10*100000000
        )

        tr.joint_trajectory.points.append(pt)

    print("PATH OK",j+1)

    return tr

def scan():

    for g in np.linspace(O,G,41):

        hits = check(L,g,g< -1.15)

    need(hits==PADS,("predicted",hits))

    print("BOTH PADS PREDICTED")

def wait(f):

    rclpy.spin_until_future_complete(
        n,f,timeout_sec=15.
    )

    need(
        f.done() and not f.cancelled(),
        "action timeout"
    )

    return f.result()

def run(cmd,k):

    global handle,active

    arm = isinstance(cmd,RobotTrajectory)

    if arm:

        goal = ExecuteTrajectory.Goal(
            trajectory=cmd
        )

        c = n.execute_client

    else:

        goal = GripperCommand.Goal()

        goal.command.position = cmd
        goal.command.max_effort = 0.

        c = gc

    need(paused()==i,"not paused")

    active,handle = True,None

    handle = wait(
        c.send_goal_async(goal)
    )

    need(handle.accepted,"rejected")

    print("GOAL ACCEPTED | steps",k,flush=True)

    f = handle.get_result_async()

    step(k)

    ans = wait(f)

    active = False

    print("STATUS",ans.status,"PAUSED",i)

    need(ans.status==4,"action failed")

    if arm:

        need(
            ans.result.error_code.val==1,
            "MoveIt"
        )

    else:

        need(
            ans.result.reached_goal
            and not ans.result.stalled,
            "gripper"
        )

def confirm(msg):

    with open("/dev/tty") as tty:

        print(msg,"| E 입력",flush=True)

        if tty.readline().strip().upper()!="E":
            raise SystemExit("CANCEL")

def stop(*_):
    raise KeyboardInterrupt


from moveit_msgs.srv import GetPositionFK
from controller_manager_msgs.srv import ListControllers


def fk17(q):

    req = GetPositionFK.Request()

    req.header.frame_id = "base_footprint"
    req.fk_link_names = ["ee_link"]

    st = req.robot_state
    st.is_diff = True

    st.joint_state.name = list(JOINTS) + [
        "gripper_joint"
    ]

    st.joint_state.position = (
        q.tolist() + [float(g)]
    )

    res = n.call(fc, req)

    need(
        res.error_code.val == 1
        and len(res.pose_stamped) == 1,
        "FK failed"
    )

    p = res.pose_stamped[0].pose.position

    return base + B @ np.array([
        p.x, p.y, p.z
    ]) * 1000


# 그리퍼의 기울기를 유지하면서
# 관절 1~4를 이용해 위치를 조정
K = np.array([
    [1., 0, 0,  0, 0],
    [0, 1, 0, -1, 0],
    [0, 0, 1, -1, 0]
])


def solve17(q, target):

    for _ in range(6):

        p = fk17(q)
        d = target - p

        if np.linalg.norm(d) < 0.005:
            return q

        J = np.column_stack([
            (fk17(q + v * 1e-5) - p) / 1e-5
            for v in K
        ])

        dq = np.linalg.solve(J, d) @ K

        need(
            np.max(abs(dq)) < 0.05,
            "IK jump"
        )

        q = q + dq

        need(
            np.max(abs(q)) < 1.5708,
            "Joint limit"
        )

    raise RuntimeError("IK failed")




from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from rclpy.signals import SignalHandlerOptions

import signal


def wait17(f, timeout=15.):

    rclpy.spin_until_future_complete(
        n, f, timeout_sec=timeout
    )

    need(
        f.done() and not f.cancelled(),
        "Action timeout"
    )

    return f.result()


def move17(tr):

    global flying, h17, result17

    goal = ExecuteTrajectory.Goal()
    goal.trajectory = tr

    h17 = None
    result17 = None
    flying = True

    h17 = wait17(
        n.execute_client.send_goal_async(goal)
    )

    need(h17.accepted, "Goal rejected")

    result17 = h17.get_result_async()

    print("GOAL ACCEPTED")

    step(4500)

    res = wait17(result17)

    flying = False

    print("STATUS:", res.status)
    print("MOVEIT:", res.result.error_code.val)

    need(
        res.status == 4
        and res.result.error_code.val == 1,
        "Execution failed"
    )


def rise(u):

    return 15 * u*u*(3-2*u)


def segment(q0, *, lift_start=False):

    p = fk17(q0)

    q = q0.copy()
    Q = []

    for j in range(41):

        target_xyz = p + [
            0, 0, rise(j/40)
        ]

        q = solve17(q, target_xyz)

        Q.append(q.copy())

    Q = np.array(Q)

    V = np.gradient(Q, .1, axis=0)

    V[[0, -1]] = 0

    need(
        np.max(abs(V)) < .15
        and np.max(abs(
            30*np.diff(Q, axis=0)
            - V[:-1] - V[1:]
        )) < .15,
        "Velocity limit"
    )

    print("MAX VELOCITY:", round(
        np.max(abs(V)), 6
    ))

    # 궤적 지점과 보간 중간점 검사
    for j in range(81):

        k = j//2

        q = Q[k]

        if j % 2:

            q = (
                (q + Q[k+1])/2
                + .0125*(V[k]-V[k+1])
            )

        dz = rise(j/80)

        need(
            np.linalg.norm(
                fk17(q)-p-[0, 0, dz]
            ) < .03,
            "Vertical path error"
        )

        if lift_start and j == 0:
            need(
                abs(dz) < 1e-9
                and np.max(abs(q-q0)) < 1e-8,
                "Start mismatch"
            )

            need(
                np.max(abs(q)) < 1.5708,
                "Joint limit"
            )

            need(
                abs(g-CLOSE) < 0.00045
                and 4.9 <= dz_run <= 5.1,
                "Lift state"
            )

            attached_ok()

            contacts = []

            pairs = validate17(
                q, float(g), details=contacts
            )

            need(
                not pairs
                or pairs == [(ID, "grasp_floor_patch")],
                ("Collision", pairs)
            )

            depths = [
                abs(float(c.depth))*1000
                for c in contacts
            ]

            print(
                "START CONTACT:", pairs,
                "DEPTH mm:", depths
            )

            need(
                all(d <= 0.001 for d in depths),
                "Too deep"
            )

            last_z = 0.0

        else:
            check(q, g, True, dz)

            if lift_start:
                z = float((fk17(q)-p)[2])

                need(
                    z > last_z,
                    ("Not ascending", j, z)
                )

                if j == 1:
                    print("FIRST CLEAR SAMPLE mm:", z)

                last_z = z

    tr = RobotTrajectory()

    jt = tr.joint_trajectory

    jt.joint_names = list(JOINTS)

    for j in range(41):

        pt = JointTrajectoryPoint()

        pt.positions = Q[j].tolist()
        pt.velocities = V[j].tolist()

        pt.time_from_start = Duration(
            sec=j//10,
            nanosec=(j%10)*100000000
        )

        jt.points.append(pt)

    print("PATH OK | 81 samples")

    return tr, Q[-1]


def observe17(target, added):

    global closed, rot, bottom0

    guard(target, G)

    e, closed, rot, bottom0 = measure(G)

    de = e-e0
    db = closed-b0

    lag = de[2]-db[2]

    xy = np.linalg.norm(
        (db-de)[:2]
    )

    print("\n===== GRASP CHECK =====")

    print("EE DELTA mm:", de.round(4))
    print("BLOCK DELTA mm:", db.round(4))
    print("BOTTOM mm:", round(bottom0, 4))
    print("Z LAG mm:", round(lag, 4))
    print("XY DRIFT mm:", round(xy, 4))

    # Gazebo에서 측정한 블록 위치로
    # MoveIt Planning Scene 갱신
    sync(closed, rot)

    need(
        np.linalg.norm(
            de-[0, 0, added]
        ) < .3,
        "Arm drift"
    )

    need(
        abs(lag) < .5
        and xy < .5
        and abs(bottom0-(5+added)) < .5,
        "Block slip or tilt"
    )

    return lag


def interrupt17(*args):

    raise KeyboardInterrupt


from contextlib import contextmanager

from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.srv import (
    GetPlanningScene,
    ApplyPlanningScene,
    GetStateValidity
)

import signal

ID = "grasp_block"

pads = ["llink2", "rlink2"]


def scene17():

    r = GetPlanningScene.Request()

    r.components.components = 22

    s = n.call(sc, r).scene

    return (
        {
            o.id: o
            for o in s.world.collision_objects
        },
        list(
            s.robot_state.attached_collision_objects
        )
    )


def change17(old, restore):

    r = ApplyPlanningScene.Request()

    r.scene.is_diff = True
    r.scene.robot_state.is_diff = True

    a = AttachedCollisionObject()

    a.link_name = "ee_link"

    a.object.id = ID

    if restore:

        a.object.operation = b"\x01"

        r.scene.world.collision_objects = [
            old
        ]

    else:

        a.object.operation = b"\x00"

        a.touch_links = pads

    r.scene.robot_state.attached_collision_objects = [
        a
    ]

    need(
        n.call(ap, r).success,
        "ApplyPlanningScene failed"
    )


@contextmanager
def carried17():

    w, attached = scene17()

    need(
        set(w) == expected
        and not attached,
        "Unexpected scene"
    )

    old = w[ID]

    need(
        len(old.primitives) == 1
        and np.allclose(
            old.primitives[0].dimensions,
            [.025, .025, .04]
        ),
        "Block shape mismatch"
    )

    try:

        change17(old, False)

        w, attached = scene17()

        need(
            set(w) == expected-{ID}
            and len(attached) == 1,
            "Attach failed"
        )

        a = attached[0]

        need(
            a.object.id == ID
            and a.link_name == "ee_link"
            and set(a.touch_links) == set(pads)
            and len(a.object.primitives) == 1,
            "Attachment mismatch"
        )

        print("ATTACHED OK")
        print("WORLD:", sorted(w))
        print("ATTACHED OBJECT:", a.object.id)
        print("TOUCH LINKS:", a.touch_links)

        yield

    finally:

        try:

            change17(old, True)

            w, attached = scene17()

            need(
                set(w) == expected
                and not attached,
                "Restore failed"
            )

            need(
                len(w[ID].primitives) == 1
                and np.allclose(
                    w[ID].primitives[0].dimensions,
                    old.primitives[0].dimensions
                ),
                "Geometry restore failed"
            )

            print("SCENE RESTORED")

        except BaseException:

            print("RESTORE UNCONFIRMED")
            print("KEEP GAZEBO PAUSED")

            raise


def validate17(q, g, *, details=None):

    pairs = set()

    for name in ("dofbot_arm", "gripper"):

        r = GetStateValidity.Request()

        r.group_name = name

        s = r.robot_state

        s.is_diff = True

        s.joint_state.name = (
            list(JOINTS) + ["gripper_joint"]
        )

        s.joint_state.position = (
            q.tolist() + [float(g)]
        )

        v = n.call(vc, r)

        need(
            v.valid or len(v.contacts) > 0,
            "Invalid state without contacts"
        )

        if details is not None:
            details.extend(v.contacts)
        for c in v.contacts:

            pairs.add(
                tuple(sorted([
                    c.contact_body_1,
                    c.contact_body_2
                ]))
            )

    return sorted(pairs)


def attached_ok():

    w, aa = scene17()

    need(
        set(w) == expected-{ID}
        and len(aa) == 1,
        "Attach failed"
    )

    a = aa[0]

    need(
        a.link_name == "ee_link"
        and a.object.id == ID
        and set(a.touch_links) == set(pads)
        and len(a.object.primitives) == 1,
        "Attachment mismatch"
    )

def detached_sync(p, R):

    r = ApplyPlanningScene.Request()

    r.scene.is_diff = True
    r.scene.robot_state.is_diff = True

    a = AttachedCollisionObject()

    a.link_name = "ee_link"
    a.object.id = ID

    a.object.operation = b"\x01"

    r.scene.robot_state.attached_collision_objects = [
        a
    ]

    need(
        n.call(ap, r).success,
        "Detach failed"
    )

    need(
        not scene17()[1],
        "Still attached"
    )

    sync(p, R)

    w, aa = scene17()

    need(
        set(w) == expected
        and not aa,
        "Scene sync failed"
    )

def home_part(q, k):

    end = q+(HOME_D-q)/k

    d = end-q

    need(
        np.max(abs(d))*1.5/4 < .15,
        "Velocity limit"
    )

    tr = RobotTrajectory()

    tr.joint_trajectory.joint_names = list(
        JOINTS
    )

    for j in range(81):

        u = j/80

        pos = q+d*u*u*(3-2*u)

        check(pos, g)

        if j % 2 == 0:

            pt = JointTrajectoryPoint()

            pt.positions = pos.tolist()

            pt.velocities = (
                d*6*u*(1-u)/4
            ).tolist()

            pt.time_from_start = Duration(
                sec=j//20,
                nanosec=(j%20)*50000000
            )

            tr.joint_trajectory.points.append(pt)

    print("HOME PATH OK | 81 samples")

    return tr, end



import argparse
import ast
import fcntl
import subprocess as sub
import xml.etree.ElementTree as xml

from pathlib import Path
from rcl_interfaces.srv import GetParameters
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from mm_grasp.move_to_pose import POSES


OPEN = -1.130
CLOSE = -1.1695

HOME = np.asarray(POSES["home"], float)

SEED = np.array([
    -.00283472,
    -.97770361,
    -.70374062,
    -.83375347,
     .0007864
])

OK = {
    tuple(sorted((ID, x)))
    for x in pads
}


def _wait_for_graph():
    stable = 0

    for _ in range(40):

        counts = (
            n.get_node_names().count("gz_ros2_control"),
            n.count_publishers("/clock"),
            n.count_publishers("/joint_states"),
        )

        stable = (
            stable + 1
            if counts == (1, 1, 1)
            else 0
        )

        if stable >= 4:
            return

        time.sleep(0.5)

    raise RuntimeError((
        "ROS discovery not stable",
        counts
    ))


def _world_reply():

    cmd = [
        "ign", "service",
        "-s", "/world/test_room/generate_world_sdf",
        "--reqtype", "ignition.msgs.SdfGeneratorConfig",
        "--reptype", "ignition.msgs.StringMsg",
        "--timeout", "10000",
        "--req",
        "global_entity_gen_config { expand_include_tags { data: true } }"
    ]

    for attempt in range(1, 4):

        try:

            r = sub.run(
                cmd,
                text=True,
                capture_output=True,
                timeout=16
            )

        except sub.TimeoutExpired:

            reason = "process timeout"

        else:

            msg = (
                r.stdout + " " + r.stderr
            ).strip()

            if (
                "Service call timed out" in msg
                or not msg
            ):

                reason = "timeout or empty reply"

            else:

                need(
                    r.returncode == 0,
                    ("SDF service error", msg[:160])
                )

                rows = [
                    x for x in r.stdout.splitlines()
                    if x.strip().startswith("data:")
                ]

                need(
                    len(rows) == 1,
                    "Invalid world SDF reply"
                )

                return rows[0]

        print(
            "WORLD READ FAILED",
            attempt,
            reason
        )

        if attempt < 3:
            time.sleep(attempt)

    raise RuntimeError(
        "World SDF unavailable after 3 reads"
    )


def world():

    line = _world_reply()

    w = xml.fromstring(
        ast.literal_eval(
            line.split(":", 1)[1].strip()
        )
    ).find("world")

    need(
        w.get("name") == "test_room"
        and abs(
            float(w.findtext("physics/max_step_size"))
            -.001
        ) < 1e-9,
        "World mismatch"
    )

    robot = w.find(
        "model[@name='mm_robot']"
    )

    r = GetParameters.Request()
    r.names = ["robot_description"]

    urdf = xml.fromstring(
        n.call(
            client(
                GetParameters,
                "/move_group/get_parameters"
            ),
            r
        ).values[0].string_value
    )

    for src in (robot, urdf):

        for name in pads:

            link = src.find(
                "link[@name='%s']" % name
            )

            boxes = link.findall(
                "collision/geometry/box"
            )

            need(
                any(
                    np.allclose(
                        np.fromstring(
                            x.get("size")
                            or x.findtext("size"),
                            sep=" "
                        ),
                        [.0185, .0018, .006]
                    )
                    for x in boxes
                ),
                "Pad missing: "+name
            )

    print("GAZEBO + MOVEIT PADS OK")

    blocks = [
        m for m in w.findall("model")
        if m.get("name", "").startswith(ID)
    ]

    if not blocks:
        return False

    m = blocks[0]

    need(
        len(blocks) == 1
        and m.get("name") == ID,
        "Duplicate block"
    )

    need(
        m.findtext(
            "static", "false"
        ).strip() in ("false", "0"),
        "Static block"
    )

    need(
        np.allclose(
            np.fromstring(
                m.findtext(
                    "link/collision/geometry/box/size"
                ),
                sep=" "
            ),
            [.025, .025, .04]
        )
        and abs(
            float(
                m.findtext("link/inertial/mass")
            )-.03
        ) < 1e-5,
        "Block model mismatch"
    )

    print("DYNAMIC BLOCK OK")

    return True


def rise(u):

    return dz_run*u*u*(3-2*u)


def check(q, grip, *args):

    need(
        np.max(abs(q)) < 1.5708,
        "Joint limit"
    )

    pairs = validate17(q, float(grip))

    need(
        not pairs,
        ("Collision", pairs)
    )


def jaws(q, start, end):

    for x in np.linspace(start, end, 61):

        pairs = set(
            validate17(q, float(x))
        )

        need(
            pairs <= OK
            if CLOSE in (start, end)
            else not pairs,
            ("Jaw collision", pairs)
        )

    if end == CLOSE:

        need(
            pairs == OK,
            ("Both pads required", pairs)
        )

    else:

        need(
            not pairs,
            "Release blocked"
        )


def state(ref, grip):

    global g

    need(paused() == i, "Clock changed")

    a = np.asarray(
        guard(ref, grip)
    )

    g = float(a[5])

    e, p, R, b = measure(grip)

    need(
        np.linalg.norm(
            fk17(a[:5])-e
        ) < .15,
        "FK mismatch"
    )

    sync(p, R)

    w, aa = scene17()

    need(
        set(w) == expected and not aa,
        "Scene mismatch"
    )

    print(
        "EE:", e.round(3),
        "BLOCK:", p.round(3),
        "BOTTOM:", round(b, 4),
        flush=True
    )

    return a[:5], e, p, R, b


def stationary(s, orig, tol=.10):

    q, e, p, R, b = s

    need(
        abs(b) < .05
        and np.linalg.norm(p-orig[2]) < tol
        and np.linalg.norm(R-orig[3]) < .01
        and R[2, 2] > .99984,
        "Block moved"
    )

    check(q, OPEN)


def grip(s, start, end):

    global pending, handle

    q = s[0]

    jaws(q, start, end)

    guard(q, start)

    need(paused() == i, "Clock changed")

    goal = GripperCommand.Goal()

    goal.command.position = end
    goal.command.max_effort = 0.

    handle = None
    pending = True

    handle = wait17(
        gc.send_goal_async(goal)
    )

    need(
        handle.accepted,
        "Gripper rejection"
    )

    f = handle.get_result_async()

    ticks = (
        800 if end == CLOSE
        else 3000 if abs(start) < .02
        else 1500
    )

    step(ticks)

    res = wait17(f)

    pending = False

    need(
        res.status == 4
        and res.result.reached_goal
        and not res.result.stalled,
        "Gripper failed"
    )

    return state(q, end)




def leg(q, target, k, *, lift_start=False):

    global HOME_D, dz_run

    if k:

        HOME_D = target

        tr, end = home_part(q, k)

    else:

        dz_run = float(target)

        need(
            .1 < abs(dz_run) < 15.4,
            "Vertical range"
        )

        tr, end = segment(q, lift_start=lift_start)

        need(
            np.linalg.norm(
                fk17(end)-fk17(q)-[0, 0, dz_run]
            ) < .03,
            "Vertical path"
        )

    return tr, end


def arm(s, target, k=0, carry=False):

    global dirty

    q, e, p, R, b = s

    gripval = CLOSE if carry else OPEN

    guard(q, gripval)

    if carry:

        need(
            b+target >= .19,
            "Floor risk"
        )

        dirty = True

        change17(
            scene17()[0][ID],
            False
        )

        attached_ok()

    try:

        tr, end = leg(q, target, k, lift_start=(carry and not k and 4.9 <= target <= 5.1 and abs(b) <= 0.001))

        need(
            paused() == i,
            "Clock changed"
        )

        if carry:

            attached_ok()

        else:

            guard(q, gripval)

    except BaseException:

        if carry:

            detached_sync(p, R)

            dirty = False

        raise

    move17(tr)

    if carry:

        _, p1, R1, _ = measure(CLOSE)

        detached_sync(p1, R1)

        dirty = False

    t = state(end, gripval)

    if not k:

        need(
            np.linalg.norm(
                t[1]-e-[0, 0, target]
            ) < .20,
            "Arm drift"
        )

    if not carry:

        check(t[0], OPEN)

    return t


def approach(p):

    pick = p + [
        -.8008,
        -.0998,
        10.
    ]

    app = solve17(
        SEED.copy(),
        pick+[0., 0., 50.]
    )

    return pick, app


def preview(s):

    global g

    q, e, p, R, b = s

    need(
        abs(b) < .05
        and R[2, 2] > .99984,
        "Block floor check"
    )

    need(
        np.linalg.norm(
            p-[353.422, -.011, 20]
        ) < 1.,
        "Outside verified test area"
    )

    need(
        abs(
            np.arctan2(R[1, 0], R[0, 0])
        ) < .015,
        "Block yaw"
    )

    jaws(q, g, OPEN)

    pick, app = approach(p)

    print("PICK TARGET mm:", pick.round(4))

    g = OPEN

    for k in (3, 2, 1):

        _, q = leg(q, app, k)

    for z in (35., 20., 5., 0.):

        _, q = leg(
            q,
            pick[2]+z-fk17(q)[2],
            0
        )

    jaws(q, OPEN, CLOSE)

    print(
        "APPROACH + DESCENT + CONTACT PREDICTION PASS"
    )


def lag(s, origin):

    de = s[1]-origin[1]
    dp = s[2]-origin[2]

    err = de-dp

    need(
        abs(err[2]) < .5
        and np.linalg.norm(err[:2]) < .5,
        "GRASP_SLIP"
    )

    return err[2]


def cycle(s, initial):

    print("\n===== 1 OPEN + APPROACH =====")

    if initial != OPEN:

        s = grip(s, initial, OPEN)

    orig = s

    pick, app = approach(s[2])

    for k in (3, 2, 1):

        s = arm(s, app, k)

        stationary(s, orig)

    print("\n===== VERTICAL DESCENT =====")

    for z in (35., 20., 5., 0.):

        s = arm(
            s,
            pick[2]+z-s[1][2]
        )

        stationary(s, orig)

    need(
        np.linalg.norm(s[1]-pick) < .12,
        "Alignment error"
    )

    print("\n===== 2 GRASP =====")

    closed = grip(s, OPEN, CLOSE)

    need(
        np.linalg.norm(
            closed[2]-s[2]
        ) < .15
        and abs(closed[4]) < .05,
        "Close shift"
    )

    need(
        set(
            validate17(closed[0], g)
        ) == OK,
        "GRASP_MISS"
    )

    print("\n===== 3 LIFT + HOLD =====")

    s = closed

    for h in (5., 20., 35., 50.):

        s = arm(
            s,
            closed[1][2]+h-s[1][2],
            carry=True
        )

        last = lag(s, closed)

        need(
            abs(s[4]-h) < .5,
            "Lift height"
        )

        print("LIFT PASS:", h)

    for ticks in (500, 500, 1000, 1000):

        step(ticks)

        s = state(s[0], CLOSE)

        now = lag(s, closed)

        speed = abs(now-last)*1000/ticks

        print(
            "SLIP mm/s:",
            round(speed, 5)
        )

        need(
            speed < .08
            and abs(s[4]-50) < .5,
            "Hold slip"
        )

        last = now

    print("3 SECOND HOLD PASS")

    print("\n===== 4 LOWER =====")

    high = s

    for h in (35., 20., 5., .30):

        s = arm(
            s,
            h-s[4],
            carry=True
        )

        lag(s, high)

        need(
            abs(s[4]-h)
            < (.10 if h < 1 else .25),
            "Place height"
        )

    print("\n===== 5 RELEASE =====")

    landed = grip(s, CLOSE, OPEN)

    need(
        np.linalg.norm(
            (landed[2]-s[2])[:2]
        ) < .5,
        "Release shift"
    )

    stationary(landed, landed)

    step(1000)

    s = state(landed[0], OPEN)

    stationary(s, landed, .02)

    need(
        np.linalg.norm(
            s[3]-landed[3]
        ) < .00246,
        "Block rotation"
    )

    print("BLOCK SETTLED")

    print("\n===== 6 RETREAT + HOME =====")

    for d in (5., 15., 15., 15.):

        s = arm(s, d)

        stationary(s, landed)

    need(
        np.linalg.norm(
            s[1]-landed[1]-[0, 0, 50]
        ) < .3,
        "Retreat drift"
    )

    for k in (3, 2, 1):

        s = arm(s, HOME, k)

        stationary(s, landed)

    step(1000)

    s = state(HOME, OPEN)

    stationary(s, landed)

    print("\n===== FINAL RESULT =====")
    print("CYCLE PASS | HOME | BLOCK STABLE")




def run_cycle(execute):

    global cm, fc, sc, ap, vc, gc
    global expected, i, owned

    cm = client(
        ListControllers,
        "/controller_manager/list_controllers"
    )

    fc = client(
        GetPositionFK,
        "/compute_fk"
    )

    sc = client(
        GetPlanningScene,
        "/get_planning_scene"
    )

    ap = client(
        ApplyPlanningScene,
        "/apply_planning_scene"
    )

    vc = client(
        GetStateValidity,
        "/check_state_validity"
    )

    gc = ActionClient(
        n,
        GripperCommand,
        "/gripper_controller/gripper_cmd"
    )

    need(
        np.allclose(HOME, 0.)
        and HOME.shape == (5,),
        "Home definition"
    )

    need(
        n.execute_client.wait_for_server(
            timeout_sec=5.
        )
        and gc.wait_for_server(
            timeout_sec=5.
        ),
        "Action servers unavailable"
    )

    _wait_for_graph()
    exists = world()

    need(
        n.get_node_names().count(
            "gz_ros2_control"
        ) == 1,
        "Gazebo controller"
    )

    need(
        all(
            n.count_publishers(x) == 1
            for x in [
                "/clock",
                "/joint_states"
            ]
        ),
        "Publisher count"
    )

    w, aa = scene17()

    expected = set(w)

    need(
        "test_floor" in w
        and expected <= {
            "test_floor",
            "grasp_floor_patch",
            ID
        }
        and not aa,
        "Unknown planning scene"
    )

    if execute:

        owned = True

        control(0)

    i = paused()

    print("START ITERATION:", i)

    r = GetPlanningScene.Request()

    r.components.components = 2

    js = n.call(
        sc, r
    ).scene.robot_state.joint_state

    raw = dict(
        zip(js.name, js.position)
    )["gripper_joint"]

    initial = (
        OPEN if abs(raw-OPEN) < .00045
        else 0.
    )

    guard(HOME, initial)

    if not exists:

        need(
            execute and ID not in w,
            "No block or stale scene"
        )

        from ament_index_python.packages import get_package_share_directory
        f = Path(get_package_share_directory("mm_grasp")) / "models/block.sdf"

        need(
            f.is_file(),
            "Block file missing"
        )

        print("SPAWNING BLOCK")

        sub.run([
            "ros2", "run", "ros_gz_sim", "create",
            "-world", "test_room",
            "-name", ID,
            "-file", str(f),
            "-x", "0.353422",
            "-y", "-0.000011",
            "-z", "0.0001",
            "-Y", "-0.002739"
        ], timeout=20, check=True)

        step(800)

        need(
            world(),
            "Spawn failed"
        )

    s = state(HOME, initial)

    print("\n===== PREFLIGHT =====")

    preview(s)

    if execute:

        need(
            paused() == i,
            "Clock changed"
        )

        guard(HOME, initial)

        cycle(s, initial)

    else:

        print("PREFLIGHT PASS | NO MOTION")


def main():

    global n, owned, flying
    global pending, handle, dirty

    parser = argparse.ArgumentParser(
        allow_abbrev=False
    )

    parser.add_argument(
        "--execute",
        action="store_true"
    )

    opt = parser.parse_args()

    need(
        os.getenv("ROS_DOMAIN_ID") == "79"
        and os.getenv("IGN_PARTITION") == "mm_pad_79",
        "Wrong environment"
    )

    lock_dir = Path.home() / ".cache" / "mm_grasp"
    lock_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
    lock = os.open(
        lock_dir,
        os.O_RDONLY | os.O_DIRECTORY
    )

    fcntl.flock(
        lock,
        fcntl.LOCK_EX | fcntl.LOCK_NB
    )

    owned = False
    flying = False
    pending = False
    dirty = False
    handle = None

    rclpy.init(
        args=[
            "--ros-args",
            "-p", "use_sim_time:=true"
        ],
        signal_handler_options=SignalHandlerOptions.NO
    )

    n = MoveItTest()

    signal.signal(signal.SIGINT, interrupt17)
    signal.signal(signal.SIGTERM, interrupt17)

    rc = 0

    try:

        run_cycle(opt.execute)

    except (Exception, KeyboardInterrupt) as ex:

        print(
            "STOP:",
            repr(ex),
            "| CHECK STATE. DO NOT RETRY."
        )

        rc = 1

        if owned:

            try:

                control(0)

            except Exception:

                print("PAUSE GAZEBO MANUALLY")

        if flying or pending:

            rc = 2

            try:

                if flying:

                    n.request_moveit_stop()

                h = h17 if flying else handle

                if h and h.accepted:

                    h.cancel_goal_async()

                    print(
                        "TERMINAL:",
                        wait17(
                            h.get_result_async(),
                            5.
                        ).status
                    )

                else:

                    print("GOAL STATE UNKNOWN")

            except Exception:

                print("STOP UNCONFIRMED")

        if dirty:

            print(
                "CHECK ATTACHED OBJECT BEFORE RECOVERY"
            )

    finally:

        if owned:

            try:

                control(0)

                print("PAUSED:", paused())

            except Exception:

                rc = 2

                print("PAUSE GAZEBO MANUALLY")

        n.destroy_node()

        rclpy.try_shutdown()

        os.close(lock)

    return rc
