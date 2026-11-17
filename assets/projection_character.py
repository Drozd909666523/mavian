"""A complete turnaround in 2D metres, with named drawing parts and joint marks.

No mesh, skin weights, per-part angle tables or authored 3D coordinates.
The four orthographic pages are supplemented by four three-quarter drawings.
"""
from math import cos, sin, radians, tau
from mavian import Contour, Drawing, Model, Path, Projection

SKIN = "#dba27b"
HAIR = "#45352e"
JACKET = "#577f86"
PANTS = "#3f5266"
SOLE = "#27323c"
BOOT = "#80604b"
SEAM = "#385d66"
INK = "#30343a"

# The artist marks each joint on the front and right pages, including hidden
# joints. Back/left marks are the corresponding orthographic coordinates.
FRONT = {
    "pelvis": (0, .82), "spine": (0, .82), "chest": (0, 1.30),
    "neck": (0, 1.30), "head": (0, 1.62),
    "arm_l": (.235, 1.28), "elbow_l": (.26, 1.00), "hand_l": (.28, .74),
    "arm_r": (-.235, 1.28), "elbow_r": (-.26, 1.00), "hand_r": (-.28, .74),
    "leg_l": (.10, .82), "knee_l": (.115, .42), "foot_l": (.13, 0), "toe_l": (.13, 0),
    "leg_r": (-.10, .82), "knee_r": (-.115, .42), "foot_r": (-.13, 0), "toe_r": (-.13, 0),
}
RIGHT = {name: (0, y) for name, (_, y) in FRONT.items()}
for side in ("l", "r"):
    RIGHT[f"elbow_{side}"] = (-.015, 1.00)
    RIGHT[f"hand_{side}"] = (-.03, .74)
    RIGHT[f"knee_{side}"] = (-.015, .42)
    RIGHT[f"toe_{side}"] = (-.17, 0)

PARENTS = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for side in ("l", "r"):
    PARENTS.update({f"arm_{side}": "chest", f"elbow_{side}": f"arm_{side}", f"hand_{side}": f"elbow_{side}",
                    f"leg_{side}": "pelvis", f"knee_{side}": f"leg_{side}", f"foot_{side}": f"knee_{side}", f"toe_{side}": f"foot_{side}"})


def outline(points):
    path = Path().move_to(*points[0])
    n = len(points)
    for i in range(n):
        a, b, c, d = (points[(i + j) % n] for j in (-1, 0, 1, 2))
        path = path.cubic_to(b[0] + (c[0]-a[0])/6, b[1] + (c[1]-a[1])/6,
                             c[0] - (d[0]-b[0])/6, c[1] - (d[1]-b[1])/6, *c)
    return path.close()


def marks(angle):
    c, s = cos(radians(angle)), sin(radians(angle))
    return {name: (c*x + s*RIGHT[name][0], y) for name, (x, y) in FRONT.items()}


def segment(a, b, width_a, width_b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length = (dx*dx+dy*dy)**.5
    nx, ny = -dy/length, dx/length
    # Corresponding controls describe the silhouette and rounded joint overlap.
    points = []
    for u, w in [(0,1),(.12,1),(.60,1),(1,1),(1.09,.7),(1.12,0),
                 (1.09,-.7),(1,-1),(.60,-1),(.12,-1),(0,-1),(-.12,0)]:
        width = width_a + (width_b-width_a)*max(0, min(1, u))
        points.append((a[0]+dx*u+nx*width*w, a[1]+dy*u+ny*width*w))
    return outline(points)


def page(angle):
    j = marks(angle)
    c, s = cos(radians(angle)), sin(radians(angle))
    side = abs(s)
    rear = abs(angle) > 90
    front = abs(angle) < 90
    parts, over = [], []

    def part(name, joint, path, fill, **options):
        parts.append(Contour(name, joint, path, fill=fill, **options))

    for limb in ("l", "r"):
        hip, knee, ankle = (j[f"{n}_{limb}"] for n in ("leg", "knee", "foot"))
        part(f"thigh_{limb}", f"leg_{limb}", segment(hip, knee, .072, .057), PANTS,
             end=f"knee_{limb}", root="waist", covered_by=["body"])
        part(f"shin_{limb}", f"knee_{limb}", segment(knee, ankle, .057, .043), PANTS,
             end=f"foot_{limb}", root=f"thigh_{limb}", covered_by=[f"shoe_{limb}"])
        sx, sy = ankle
        # The source drawings include shoe height, heel and toe; the renderer
        # registers the complete outline at the ankle mark.
        shoe = [(.058,.02),(.054,.057),(.032,.080),(0,.085),(-.032,.080),(-.054,.057),
                (-.058,.02),(-.055,-.035),(-.035,-.063),(0,-.07),(.035,-.063),(.055,-.035)]
        profile = [(.050,.02),(.047,.055),(.035,.080),(0,.085),(-.045,.065),(-.135,.044),
                   (-.195,.015),(-.193,-.020),(-.155,-.032),(-.070,-.034),(.015,-.032),(.049,-.020)]
        if s < 0:
            profile = [(-profile[(6-i) % 12][0], profile[(6-i) % 12][1]) for i in range(12)]
        points = [(sx+(1-side)*a[0]+side*b[0], sy+(1-side)*a[1]+side*b[1]) for a,b in zip(shoe,profile)]
        part(f"shoe_{limb}", f"foot_{limb}", outline(points), BOOT, depth=.004)
        sole = [(sx+(x-sx)*.80, sy-.024+(y-sy+.07)*.12) for x,y in points]
        part(f"sole_{limb}", f"foot_{limb}", outline(sole), SOLE, line=.25, depth=.008, frame=f"shoe_{limb}")
        over.append((f"shoe_{limb}", f"shin_{limb}"))
        over.append((f"sole_{limb}", f"shoe_{limb}"))

    waist_width = .16*(1-side)+.12*side
    part("waist", "pelvis", Path.polygon([(-waist_width,.86),(waist_width,.86),(.9*waist_width,.72),(-.9*waist_width,.72)]), PANTS,
         covered_by=["body"])
    width = .215*(1-side)+.135*side
    body = [(-width,.84),(width,.84),(width*1.05,1.04),(width*1.02,1.27),
            (width*.74,1.36),(-width*.74,1.36),(-width*1.02,1.27),(-width*1.05,1.04)]
    # Keep the same traversal as every other body page.
    part("body", "pelvis", outline(body), JACKET, end="chest", view_joint="chest", depth=.003)
    part("neck", "chest", segment(j["chest"], j["head"], .046, .043), SKIN,
         end="head", covered_by=["body", "head"])

    for limb in ("l", "r"):
        a, e, h = (j[f"{n}_{limb}"] for n in ("arm", "elbow", "hand"))
        arm_width = .058*(1-side)+.051*side
        part(f"upper_arm_{limb}", f"arm_{limb}", segment(a,e,arm_width,.046), JACKET,
             end=f"elbow_{limb}", root="body")
        part(f"forearm_{limb}", f"elbow_{limb}", segment(e,h,.046,.029), JACKET,
             end=f"hand_{limb}", root=f"upper_arm_{limb}", covered_by=[f"hand_{limb}"])
        part(f"hand_{limb}", f"hand_{limb}", Path.ellipse(.043*(1-side)+.035*side,.059,center=h), SKIN,
             orient=(f"elbow_{limb}",f"hand_{limb}"), depth=.004)

    hx, hy = j["head"]
    head_rx = .185*(1-side)+.155*side
    part("head", "head", Path.ellipse(head_rx,.216,center=(hx,hy)), SKIN, orient=("chest","head"), depth=.008)
    hair_front = [(.180,.045),(.182,.150),(.125,.205),(.065,.235),(-.015,.228),(-.080,.235),(-.15,.192),(-.19,.120),
                  (-.177,.055),(-.13,.090),(-.07,.105),(-.015,.125),(.04,.103),(.10,.098),(.14,.070),(.17,.045)]
    hair_back = [(.17,-.040),(.185,.12),(.125,.205),(.065,.235),(-.015,.228),(-.080,.235),(-.15,.192),(-.18,.10),
                 (-.16,-.07),(-.13,-.11),(-.07,-.13),(-.015,-.14),(.04,-.125),(.10,-.1),(.14,-.07),(.16,-.05)]
    hair = hair_back if rear else hair_front
    hair = [(hx+x*(1-.18*side),hy+y) for x,y in hair]
    part("hair", "head", outline(hair), HAIR, line=.35, frame="head", depth=.016)
    over += [("head","neck"),("body","neck"),("hair","head")]

    # Face and ear placement is drawn on each page in the same head frame.
    # Three-quarter pages keep the nose on the face until it meets the profile.
    for limb, sign in (("l",1),("r",-1)):
        near = sign*s >= 0
        if side < .99 or near:
            ex = sign*.178*c + .055*s
            part(f"ear_{limb}", "head", Path.ellipse(.023,.039,center=(hx+ex,hy-.010)), SKIN,
                 frame="head", clip_to_frame=False, root="head", depth=.009)
            over.append((f"ear_{limb}","head"))
            ear_line = Path().move_to(hx+ex-.006,hy+.012).cubic_to(hx+ex+.013,hy+.019,hx+ex+.014,hy-.019,hx+ex-.003,hy-.020)
            part(f"ear_line_{limb}","head",ear_line,None,frame="head",clip_to_frame=False,line=.35,depth=.025)
            over.append((f"ear_line_{limb}",f"ear_{limb}"))
        if abs(angle) < 91 and (side < .99 or near):
            eye_x = sign*.063*c - .115*s
            part(f"eye_{limb}", "head", Path.ellipse(.012*(1-side)+.008*side,.022,center=(hx+eye_x,hy+.035)), INK,
                 line=0, frame="head", depth=.024)
            over.append((f"eye_{limb}","head"))
    if abs(angle) < 91:
        nx = -.15*s
        nose_front = [(.007*cos(tau*i/8),.014*sin(tau*i/8)) for i in range(8)]
        nose_side = [(.010,-.008),(.002,.012),(-.021,.027),(-.030,.014),(-.029,-.006),(-.016,-.018),(.004,-.018),(.012,-.010)]
        if s<0:
            nose_side = [(-nose_side[(4-i)%8][0],nose_side[(4-i)%8][1]) for i in range(8)]
        nose = outline([(hx+nx+(1-side)*a[0]+side*b[0],hy-.018+(1-side)*a[1]+side*b[1]) for a,b in zip(nose_front,nose_side)])
        part("nose", "head", nose, SKIN,
             frame="head", clip_to_frame=False, root="head", depth=.012)
        mouth_x = -.112*s
        mouth_w = .046*(1-side)+.017*side
        drop = .024*(1-side)+.004*side
        mouth = Path().move_to(hx+mouth_x-mouth_w,hy-.090).cubic_to(hx+mouth_x-mouth_w*.5,hy-.090-drop,hx+mouth_x+mouth_w*.5,hy-.090-drop,hx+mouth_x+mouth_w,hy-.090)
        part("mouth","head",mouth,None,frame="head",depth=.025)
        over += [("nose","head"),("mouth","head")]
    if front:
        zipper_x = -.12*s
        part("zipper","pelvis",Path().move_to(zipper_x,.85).line_to(zipper_x,1.31),None,
             frame="body",line=.45,depth=.012)
        badge_x = .105*c-.11*s
        badge = Path.polygon([(badge_x-.025,1.20),(badge_x+.025,1.20),(badge_x+.025,1.24),(badge_x-.025,1.24)])
        part("badge","pelvis",badge,"#e2c785",frame="body",line=.25,depth=.014)
        over += [("zipper","body"),("badge","body")]
    if rear:
        seam = Path().move_to(-width*.8,1.22).cubic_to(-width*.4,1.20,width*.4,1.20,width*.8,1.22)
        part("back_seam","pelvis",seam,None,frame="body",line=.4,depth=.014)
        over.append(("back_seam","body"))
    for limb in ("l","r"):
        over.append((f"hand_{limb}",f"forearm_{limb}"))
        over += [("body",f"thigh_{limb}"),("body",f"upper_arm_{limb}")]
    return Projection(j, parts, over=over)


PROJECTIONS = {angle:page(angle) for angle in (-180,-135,-90,-45,0,45,90,135)}
MODEL = Model.from_projections("projection_hero", PARENTS, PROJECTIONS,
                               feet=[("l","foot_l","toe_l"),("r","foot_r","toe_r")],shadow=.28)
MODEL = MODEL.with_poses({
    "wave": MODEL.pose("rest", arm_l=(-150,12), elbow_l=35),
    "crouch": MODEL.pose("rest", spine=-20, leg=(55,3), knee=-95, foot=40, arm=(-35,12), elbow=40),
})


def grip_overlays():
    # Contact-owned details are separate from the static orthographic pages.
    grip = (Path().move_to(-.04,-.025).cubic_to(-.05,.005,-.045,.04,-.034,.06)
            .line_to(-.03,.085).cubic_to(-.02,.105,-.01,.095,0,.083)
            .cubic_to(.025,.10,.04,.085,.037,.06).line_to(.04,.02)
            .cubic_to(.045,-.015,.015,-.035,-.04,-.025).close())
    return Drawing([Contour("grip_r","hand_r",grip,fill=SKIN,grip=True,root="hand_r",depth=.008)])
