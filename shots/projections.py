"""A complete character compiled from eight labelled 2D turnaround pages."""
import sys
from pathlib import Path as FilePath
sys.path.insert(0,str(FilePath(__file__).resolve().parent.parent / "assets"))
from projection_character import INK, MODEL, PROJECTIONS, grip_overlays
from mavian import MANNEQUIN, Actor, Box, Ground, Prop, Shot, Style, Watch, grab, key, keys, release


def turn():
    hero = Actor(MODEL, facing=keys({0:0,2:90,4:180,6:270,8:360},ease="linear"))
    return Shot(actors=[hero],camera=Watch(pos=(0,1.20,4.8),target=(0,.95,0),fov=32),
                size=(960,720),fps=24,length=8,draw_on=1,ground=Ground(grid=False),
                style=Style(ink=INK,line=.014,boil=0,pressure=0))


def poses():
    hero = Actor(MODEL,poses=keys({0:"rest",.8:"wave",1.8:"rest",2.8:"crouch",3.8:"rest"}),
                 facing=keys({0:0,2:0,4:35}))
    return Shot(actors=[hero],camera=Watch(pos=(0,1.2,4.8),target=(0,.95,0),fov=32),
                size=(960,720),fps=24,length=4,draw_on=1,ground=Ground(grid=False),
                style=Style(ink=INK,line=.014,boil=0,pressure=0))


def views():
    actors=[Actor(MODEL,path=(x,0),facing=angle) for x,angle in [(-1.8,0),(-.6,-90),(.6,180),(1.8,90)]]
    return Shot(actors=actors,camera=Watch(pos=(0,1.1,8.5),target=(0,.9,0),fov=38),
                size=(1280,720),fps=24,length=1,draw_on=1,ground=Ground(grid=False),
                style=Style(ink=INK,line=.014,boil=0,pressure=0))


def interact():
    model=MANNEQUIN.with_projections(PROJECTIONS,overlays=grip_overlays()).with_poses({
        "carry":MANNEQUIN.pose("stand",arm_r=(65,6),elbow_r=100),
    })
    hero=Actor(model,poses=keys({0:key("stand",plant="l"),1:key("stand",plant="l"),
                                1.45:key("carry",plant="l"),1.8:key("carry",plant="l"),2.75:key("stand",plant="l")}))
    support=Prop(Box(.4,1,.4),at=(-.30,0,.35),name="pedestal",fill="#a6af9b")
    cup=Prop(Box(.13,.17,.13),at=(-.30,1,.35),name="cup",fill="#e8c77e")
    return Shot(actors=[hero],props=[support,cup],camera=Watch(pos=(3.6,1.8,.65),target=(-.12,.95,.1),fov=36),
                actions=[grab(hero,"hand_r",cup,at=1),release(hero,"hand_r",cup,at=2.4,onto=support)],
                size=(960,720),fps=24,length=3,draw_on=1,ground=Ground(grid=False),
                style=Style(ink=INK,line=.014,boil=0,pressure=0))


shot=turn()
variants={"poses":poses(),"views":views(),"interact":interact()}
