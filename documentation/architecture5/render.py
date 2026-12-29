"""Rebuild both SELENE diagrams with Python 3 and Matplotlib 3.7+.
All coordinates refer to the same 1600 by 960 artboard. Text stays vector
geometry in the SVG so editors and browsers need no project fonts.
"""
from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import FancyBboxPatch, Polygon, Rectangle

DEST = Path(__file__).resolve().parent
W, H = 1600, 960
PAPER, WHITE, INK, QUIET = "#F7F9F8", "#FFFFFF", "#102B39", "#405E69"
SEA, MINT = "#006F68", "#69E8C6"
BLUE, ORANGE = "#235884", "#AA4B22"
LINE = "#BDD0D2"
SANS, MONO = "DejaVu Sans", "DejaVu Sans Mono"
mpl.rcParams.update({"svg.fonttype": "path", "svg.hashsalt": "selene5", "font.family": SANS})


class Plate:
    def __init__(self, number, title, subtitle):
        self.fig = plt.figure(figsize=(16, 9.6), dpi=100, facecolor=PAPER)
        self.ax = self.fig.add_axes([0, 0, 1, 1], xlim=(0, W), ylim=(H, 0))
        self.ax.set_axis_off()
        self.labels = []
        self.box(0, 0, W, 142, INK)
        self.label(64, 32, "SELENE  5.0    /    ENGINEERING DRAWINGS", 15, MINT, mono=True)
        self.label(1536, 32, "FIG.  " + number, 15, MINT, anchor="right", mono=True)
        self.label(62, 75, title, 37, WHITE, strong=True)
        self.label(64, 115, subtitle, 19, "#D2E3E6")

    def box(self, x, y, w, h, bg, rim=None, radius=0):
        kw = dict(facecolor=bg, edgecolor=rim or "none", linewidth=1)
        if radius:
            self.ax.add_patch(FancyBboxPatch((x, y), w, h,
                boxstyle=f"round,pad=0,rounding_size={radius}", **kw))
        else:
            self.ax.add_patch(Rectangle((x, y), w, h, **kw))

    def label(self, x, y, text, size=19, color=INK, strong=False, mono=False, anchor="left", limit=1450):
        t = self.ax.text(x, y, text, ha=anchor, va="center", color=color, fontsize=.72*size,
                         fontfamily=MONO if mono else SANS, fontweight="bold" if strong else "normal")
        self.labels.append((t, limit))

    def node(self, x, y, w, kind, name, lines, theme="green", mono=False):
        color = {"green": SEA, "blue": BLUE, "orange": ORANGE}[theme]
        self.box(x, y, w, 184, WHITE, LINE, 10)
        self.box(x+1, y+12, 5, 38, color)
        self.label(x+22, y+30, kind, 16, color, True, True, limit=w-38)
        self.label(x+21, y+70, name, 24.5, INK, True, mono, limit=w-37)
        for i, v in enumerate(lines):
            self.label(x+22, y+108+i*27, v, 18.5, QUIET, limit=w-38)

    def edge(self, points, color=SEA, dashed=False):
        x, y = zip(*points)
        self.ax.plot(x, y, color=color, linewidth=2.3, linestyle=(0,(4,3)) if dashed else "-",
                     solid_joinstyle="round", solid_capstyle="round")
        prev, tip = points[-2:]
        a, b = tip[0]-prev[0], tip[1]-prev[1]
        d = (a*a+b*b)**.5
        assert d>14
        a, b = a/d, b/d
        end = [(tip[0]-13*a+v*b,tip[1]-13*b-v*a) for v in (7,-7)]
        self.ax.add_patch(Polygon([tip]+end, facecolor=color, edgecolor=color, zorder=2.1))

    def mid(self, x, y, text, color=SEA, size=16.5, mono=False, limit=1450):
        self.label(x,y,text,size,color,True,mono,"center",limit)

    def footer(self, notes):
        self.box(0, 798, W, 162, "#E7EFEE")
        for i, (kind, line1, line2) in enumerate(notes):
            x = [64,573,1084][i]
            if i:
                self.box(x-27,825,1.5,102,LINE)
            self.label(x,838,kind,16,SEA,True,True,limit=453)
            self.label(x,875,line1,18.5,INK,limit=457)
            self.label(x,903,line2,18.5,INK,limit=457)

    def save(self, filename):
        self.fig.canvas.draw()
        for t, limit in self.labels:
            box = t.get_window_extent()
            assert box.width <= limit, (t.get_text(),box.width,limit)
            assert box.x0 >= 0 and box.x1 <= W and box.y0 >= 0 and box.y1 <= H, t.get_text()
        self.fig.savefig(DEST/(filename+".svg"),metadata={"Date":None,"Creator":"SELENE engineering project"})
        self.fig.savefig(DEST/(filename+".png"),dpi=160,metadata={"Software":"SELENE engineering project"})
        plt.close(self.fig)


def system():
    p = Plate("01","How the MATLAB rover chooses its next command",
              "A surveyed map and noisy measurements enter the controller. The simulator keeps the true pose for scoring.")
    p.node(64,225,336,"01   /   INPUT","Terrain survey",[
        "NASA LOLA or synthetic map",
        "Slope, roughness and hazards",
        "Fixed start and destination"],"blue")
    p.node(542,225,418,"02   /   ONBOARD","Planning and control",[
        "Repair a route as hazards appear.",
        "Track it with an energy reserve.",
        "Limit speed or brake on risk."])
    p.node(1126,225,410,"03   /   SIMULATOR","Rover dynamics",[
        "Use a planar or six-wheel model.",
        "Integrate motion and battery use.",
        "Apply scripted faults and traction."],"blue")
    p.node(1126,532,410,"04   /   SIMULATOR","Sensor model",[
        "Read IMU, encoders and battery.",
        "Delay or drop landmark packets.",
        "Cast 31 simulated range beams."],"blue")
    p.node(542,532,418,"05   /   ONBOARD","Estimation and slip",[
        "Correct the EKF at acquisition time.",
        "Replay motion to the current tick.",
        "Run fixed rules or a guarded tree."])
    p.node(64,532,336,"06   /   VALIDATION","Mission record",[
        "Compare truth and estimate.",
        "Check clearance and stops.",
        "Save outcomes and telemetry."],"orange")
    p.edge([(400,318),(542,318)],BLUE)
    p.mid(471,297,"Survey",BLUE)
    p.edge([(960,318),(1126,318)])
    p.mid(1043,297,"Wheel targets")
    p.edge([(1331,409),(1331,532)],BLUE)
    p.label(1351,470,"Plant state",17,BLUE,True)
    p.edge([(1126,631),(960,631)],BLUE)
    p.mid(1043,609,"Measurements",BLUE)
    p.edge([(652,532),(652,409)])
    p.label(670,458,"Pose, uncertainty",17,SEA,True)
    p.label(670,481,"and slip alert",17,SEA,True)
    p.edge([(1126,564),(1040,564),(1040,471),(919,471),(919,409)],BLUE)
    p.mid(1007,446,"Tilt, scan, charge",BLUE,16)
    p.edge([(542,631),(400,631)],ORANGE,True)
    p.mid(471,609,"Estimate",ORANGE)
    p.edge([(232,225),(232,191),(1331,191),(1331,225)],BLUE)
    p.mid(783,169,"Elevation grid for the plant",BLUE)
    p.edge([(1536,356),(1568,356),(1568,771),(232,771),(232,716)],ORANGE,True)
    p.mid(842,749,"Simulator truth goes to the evaluation log",ORANGE)
    p.footer([("MAP SCALE","The 1 m grid interpolates a 5 m product.","It cannot establish wheel-scale relief."),
              ("SAMPLE RATES","Motion updates every 50 ms. The scan","refreshes at 10 Hz and slip at 4 Hz."),
              ("MODEL BOUNDARY","The six-wheel solver uses quasi-static","support. Simscape is a separate bench.")])
    p.save("system")


def ros():
    p = Plate("02","How ROS 2 routes each motion request",
              "Jazzy companion design. Topic names use the /selene/ prefix unless they begin with a slash. The full launch awaits verification.")
    p.node(64,230,356,"PYTHON   /   PLANT","rover_sim",[
        "Six-wheel simulation at 20 Hz",
        "Sensors, survey and /clock",
        "Independent command timeout"],"blue",True)
    p.node(619,230,362,"PYTHON   /   LOCALIZATION","estimator",[
        "Fuse gyro and middle encoders.",
        "Blend landmark fixes at 2 Hz.",
        "Publish pose and map transform."],"green",True)
    p.node(1180,230,356,"PYTHON   /   ACTION SERVER","mission",[
        "Accept a navigate goal.",
        "Plan with grade-weighted A*.",
        "Track the next waypoint."],"green",True)
    p.node(619,562,362,"C++17   /   COMMAND GATE","supervisor",[
        "Check timestamps and charge.",
        "Cap speed on a slip alert.",
        "Latch a stop on the estop call."],"orange",True)
    p.edge([(420,325),(619,325)],BLUE)
    p.mid(519,278,"imu · landmark",BLUE,16,True)
    p.mid(519,300,"joint_states",BLUE,16,True)
    p.edge([(981,325),(1180,325)])
    p.mid(1080,303,"odom",SEA,17,True)
    p.edge([(242,230),(242,193),(1358,193),(1358,230)],BLUE)
    p.mid(800,170,"terrain_map",BLUE,17,True)
    p.edge([(1358,414),(1358,627),(981,627)])
    p.mid(1169,579,"request",SEA,17,True)
    p.mid(1169,602,"Stamped velocity",SEA,16)
    p.edge([(355,414),(355,599),(619,599)],BLUE)
    p.mid(485,545,"imu · joint_states",BLUE,16,True)
    p.mid(485,568,"scan · battery_state",BLUE,16,True)
    p.edge([(619,701),(156,701),(156,414)],ORANGE)
    p.mid(386,649,"cmd_vel",ORANGE,17,True)
    p.mid(386,674,"Guarded velocity or zero",ORANGE)
    p.mid(799,460,"Actuation deadline",ORANGE,18)
    p.mid(799,489,"200 ms of simulated time",QUIET,16)
    p.mid(799,512,"250 ms of wall time at the plant",QUIET,16)
    p.footer([("TRANSFORMS","robot_state_publisher reads joint_states.","RViz uses /tf, /tf_static and the URDF."),
              ("MONITORING","Watch /diagnostics, safety_status and","slip_status. Use estop to latch a stop."),
              ("TEST BOUNDARY","The offline loop and the two-node MATLAB","DDS bench are separate from this graph.")])
    p.save("ros2")


if __name__ == "__main__":
    system()
    ros()
