"""Build documentation/SELENE5-slides.pdf from the checked-in experiment and film frames.

Run python3 tools/slides5.py with ReportLab installed. Uses Avenir Next on macOS
or an installed DejaVu Sans family on Linux. No network or simulation required.
"""
import csv
import json
import math
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "documentation"
DATA = DOC / "evidence" / "v5"
OUTPUT = DOC / "SELENE5-slides.pdf"
W, H = 960, 540
BG, INK, MUTED, RULE = "#07141c", "#eff7f5", "#b2cbd4", "#335360"
MINT, GOLD, RED = "#63efd0", "#ffbc6e", "#ff9176"


def records(name):
    with (DATA / name).open(newline="") as f:
        return list(csv.DictReader(f))


def fonts():
    mac = Path("/System/Library/Fonts/Avenir Next.ttc")
    for name, idx, suffix in (("Body", 5, ""), ("Strong", 0, "-Bold"),
                              ("Demi", 2, "-Bold"), ("Note", 4, "-Oblique")):
        if mac.exists():
            font = TTFont(name, str(mac), subfontIndex=idx)
        else:
            path = Path("/usr/share/fonts/truetype/dejavu") / f"DejaVuSans{suffix}.ttf"
            if not path.exists() and name == "Note":
                path = path.with_name("DejaVuSans.ttf")
            font = TTFont(name, str(path))
        pdfmetrics.registerFont(font)


class Deck:
    """Use top-left coordinates. Every string gets an explicit layout allowance."""
    def __init__(self):
        fonts()
        self.pdf = canvas.Canvas(str(OUTPUT), pagesize=(W, H), pageCompression=1)
        self.pdf.setTitle("SELENE 5.0 | Can a lunar rover stop on a slope?")
        self.pdf.setAuthor("SELENE 5.0")
        self.pdf.setCreator("SELENE 5.0")
        self.pdf.setSubject("Lunar terrain, route selection and braking in simulation")
        self.page = 0

    def text(self, x, y, msg, size=18, color=INK, face="Body", width=None, right=False):
        width = width or (x - 44 if right else W - x - 44)
        length = pdfmetrics.stringWidth(str(msg), face, size)
        if length > width:
            size *= width / length
        assert size >= 10 and length < width * 1.17, (self.page, msg, length, width)
        self.pdf.setFont(face, size)
        self.pdf.setFillColor(HexColor(color))
        draw = self.pdf.drawRightString if right else self.pdf.drawString
        draw(x, H - y, str(msg))

    def lines(self, x, y, strings, size=18, color=INK, face="Body", width=315):
        fit = min(size, *(size * width / pdfmetrics.stringWidth(s, face, size) for s in strings))
        assert fit >= size * .86, (self.page, strings, fit)
        for i, s in enumerate(strings):
            self.text(x, y + i * size * 1.37, s, fit, color, face, width)

    def image(self, stem, region, x, y, width):
        """Select an unaltered map, model view or chart from the recorded film."""
        left, top, sw, sh = region
        scale = width / sw
        height = sh * scale
        assert x >= 0 and y >= 0 and x + width <= W and y + height <= H
        self.pdf.saveState()
        cut = self.pdf.beginPath()
        cut.rect(x, H - y - height, width, height)
        self.pdf.clipPath(cut, stroke=0, fill=0)
        self.pdf.drawImage(str(DOC / "stills5" / (stem + ".png")),
                           x - left * scale, H - y - (720 - top) * scale,
                           1280 * scale, 720 * scale)
        self.pdf.restoreState()

    def start(self, title, subtitle=None):
        self.page += 1
        self.pdf.setFillColor(HexColor(BG))
        self.pdf.rect(0, 0, W, H, fill=1, stroke=0)
        self.pdf.bookmarkPage(str(self.page))
        self.pdf.addOutlineEntry(title, str(self.page))
        if subtitle:
            self.text(44, 59, title, 32, INK, "Strong")
            self.text(45, 96, subtitle, 18, MUTED)

    def end(self, source=None):
        if source:
            self.text(45, 511, source, 11, MUTED, "Note", 818)
            self.text(916, 511, f"{self.page:02d}", 12, MINT, "Demi", 24, True)
        self.pdf.showPage()

    def table(self, headers, rows, edges, colors, y=158, dy=49):
        for idx, row in enumerate([headers] + rows):
            baseline = y + idx * dy
            for i, cell in enumerate(row):
                right = bool(i)
                width = (edges[i] - edges[i-1]) if i > 0 else edges[1] - edges[0] - 100
                self.text(edges[i], baseline, cell, 16 if not idx else 19,
                          MUTED if not idx else colors[i], "Demi" if i or not idx else "Body",
                          width - 8, right)
            self.pdf.setStrokeColor(HexColor(RULE))
            self.pdf.setLineWidth(.6)
            self.pdf.line(edges[0], H - baseline - 14, edges[-1], H - baseline - 14)


def main():
    nav = json.loads((DATA / "nav-summary.json").read_text())
    names = ["synthetic", "development", "heldout", "NASA"]
    for key, counts in zip(names, [(481, 19), (20, 30), (22, 28), (42, 58)]):
        for policy in ("distance", "grade"):
            s = nav[key][policy]
            assert (s["outcomes"]["arrived"], s["outcomes"]["no-launch"]) == counts
            assert s["assigned"] == sum(counts)
    paired = nav["synthetic"]["paired"]
    assert nav["synthetic"]["common_arrivals"] == 481
    drive = records("ros-drive.csv")
    valid = [r for r in drive if r["est_x"] and r["est_y"]]
    mse = sum((float(r["x"]) - float(r["est_x"])) ** 2 +
              (float(r["y"]) - float(r["est_y"])) ** 2 for r in valid) / len(valid)
    assert len(valid) == 812 and drive[-1]["parked"] == "1"
    assert abs(float(drive[-1]["t"]) - 41.05) < .001
    faults = [r for r in records("ros-offline.csv") if r["case"] != "nominal"]
    assert len(faults) == 25 and all(float(r["final_mps"]) == 0 for r in faults)
    assert max(int(r["delay_to_zero_sim_ms"]) for r in faults) == 200
    trials = records("physics-runs.csv")
    failed = [r for r in trials if not int(r["final_park"])]
    assert len(trials) == 60 and len(failed) == 5
    assert all(r["case"] == "low_grip_descent" for r in failed)
    selected = {r["case"]: r for r in trials if float(r["demand_mps"]) == .6}

    d = Deck()
    d.start("SELENE 5.0")
    d.image("intro", (505, 125, 744, 442), 355, 87, 605)
    d.text(46, 193, "SELENE 5.0", 51, MINT, "Strong", 307)
    d.lines(48, 258, ["Can a lunar rover", "stop on a slope?"], 31, INK, "Demi", 300)
    d.text(48, 364, "Six-wheel rover simulation", 18, MUTED, width=298)
    d.end()

    d.start("Lunar maps show slope but leave grip uncertain",
            "The terrain model uses 100 elevation maps from four regions near the Moon’s south pole.")
    d.image("surface", (48, 190, 720, 450), 45, 134, 510)
    d.text(591, 178, "1,304 of 14,300", 34, MINT, "Strong", 325)
    d.lines(592, 209, ["native cells contained a laser", "return. Gold dots mark those cells."], width=324)
    d.lines(592, 285, ["The planner interpolates a 5 m", "grid to 1 m spacing. A wheel has", "a radius of just 0.14 m."], width=324)
    d.lines(592, 388, ["The maps show regional slopes.", "The simulation must assume", "local grip and rock clearance."], 18, GOLD, "Demi", 324)
    d.text(45, 475, "Connecting ridge, window 13. White dashes show the test route.", 14, MUTED, width=513)
    d.end("Source   NASA Goddard, LRO/LOLA, PGDA product 78. Barker et al. (2021), doi.org/10.1016/j.pss.2020.105119.")

    d.start("Both planners rejected 58 of 100 lunar routes",
            "Both A* policies rejected the same lunar maps because an exclusion zone covered the start or goal.")
    entries = []
    for key, label in zip(names[:3], ["Synthetic terrain", "Lunar development sites", "Held-out lunar sites"]):
        rec = nav[key]["grade"]
        entries.append([label, rec["assigned"], rec["outcomes"]["arrived"], rec["outcomes"]["no-launch"]])
    d.table(["Maps per policy", "Assigned", "Arrived", "Did not launch"], entries,
            [45, 507, 685, 914], [INK, INK, MINT, GOLD], y=156, dy=54)
    d.lines(45, 395, ["Every accepted lunar route ran straight for 32 m. These maps tested whether",
                      "to launch, but gave the planners no chance to choose between detours."], 21, INK, "Demi", 855)
    d.end("Source   SELENE 5 portable navigation trials. The two policies used the same 600 maps and fixed endpoints.")

    d.start("Gentler routes took longer on synthetic terrain",
            "The grade-aware policy penalised steep terrain and reduced speed on slopes.")
    rows = []
    for key, label, pattern, unit in [("pitch_deg", "Peak pitch", ".2f", "°"),
                                     ("roll_deg", "Peak roll", ".2f", "°"),
                                     ("seconds", "Travel time", ".2f", " s"),
                                     ("Wh", "Battery use", ".3f", " Wh")]:
        metric = paired[key]
        lo, hi = metric["paired_bootstrap95"]
        values = [format(metric[k], pattern) + unit for k in ("distance", "grade")]
        interval = f"{lo:+{pattern}} to {hi:+{pattern}}{unit}".replace("-", "−")
        rows.append([label, *values, interval])
    d.table(["Mean per drive", "Distance only", "Grade-aware", "95% interval for change"], rows,
            [45, 398, 615, 914], [INK, INK, MINT, MUTED], y=151, dy=45)
    d.lines(45, 402, ["The 22 paired arrivals on held-out lunar maps showed a different result.",
                      "Mean peak pitch stayed at 6.47° and energy use rose by 15.3%."], 20, INK, "Demi", 854)
    d.end("Source   481 synthetic arrival pairs and 5,000 paired bootstrap samples. Pitch and roll come from local terrain gradients.")

    d.start("The rover followed a turn using estimated position",
            "A separate test combined simulated wheel encoders, a gyro and landmark fixes every 0.5 s.")
    d.image("map", (48, 190, 720, 450), 45, 134, 510)
    d.text(592, 181, f"{math.sqrt(mse)*1000:.1f} mm", 40, MINT, "Strong", 310)
    d.lines(593, 212, ["Root mean square position error", "over 812 valid estimates."], width=320)
    d.lines(593, 291, ["The white route turns north.", "The green trace shows where", "the simulated rover travelled."], width=319)
    d.lines(593, 393, ["It stopped 0.22 m from the goal", f"after {float(drive[-1]['path']):.2f} m of travel in 41.05 s."], 18, INK, "Demi", 321)
    d.text(45, 475, "Connecting ridge, window 13. The marker shows the rover at 38.45 s.", 14, MUTED, width=512)
    d.end("Source   SELENE 5 offline turning test, 20 Hz. The first nine samples preceded the first landmark fix.")

    d.start("Six wheel contacts determine the load distribution",
            "The reduced model updates wheel speeds and body motion while the suspension follows the terrain.")
    d.image("rig", (40, 180, 744, 442), 35, 133, 535)
    d.text(595, 176, "27.2 kg", 40, MINT, "Strong", 305)
    d.lines(596, 206, ["Rover mass under simulated", "lunar gravity of 1.62 m/s²."], width=316)
    d.lines(596, 281, ["Each wheel can apply up to", "0.95 N·m of torque. Friction", "limits the force at the ground."], width=316)
    d.lines(596, 390, ["The braking study covered 12", "cases at five speed settings", "from 0.4 to 0.8 m/s."], 18, INK, "Demi", 316)
    d.text(45, 475, "Rocker-bogie suspension on a synthetic bump course at 6.05 s.", 14, MUTED, width=518)
    d.end("Source   SELENE 5 six-wheel Python model. The chassis moves in a plane with quasi-static support at six contacts.")

    d.start("The rover needed 15 cm more room downhill",
            "Both runs used a 0.60 m/s speed command and a friction coefficient of 0.64.")
    d.image("brake", (39, 195, 700, 432), 32, 132, 530)
    for pos, key, desc, color in [(178, "cruise", "Level ground", MINT), (296, "descent", "10° descent", GOLD)]:
        rec = selected[key]
        d.text(598, pos, f"{float(rec['braking_travel_m']):.3f} m", 36, color, "Strong", 315)
        d.text(599, pos+33, desc, 19, color, "Demi", 315)
        d.text(599, pos+59, f"Approach speed of {float(rec['speed_before_mps']):.3f} m/s", 17, INK, width=315)
    d.lines(599, 410, ["The rover approached faster", "downhill. It stopped and held", "its position in both trials."], 17, INK, width=315)
    d.end("Source   SELENE 5 six-wheel braking trials. The test measures travel in the three seconds after a zero-speed request.")

    d.start("On loose ground the rover accelerated after braking",
            "A 10° slope requires a friction coefficient of at least 0.176 to hold the rover at rest.")
    d.image("slide", (39, 195, 700, 432), 32, 132, 530)
    test = selected["low_grip_descent"]
    d.text(593, 178, f"{float(test['end_speed_mps']):.2f} m/s", 39, RED, "Strong", 318)
    d.lines(594, 212, ["Speed after 3 s at μ = 0.08.", f"The rover started at {float(test['speed_before_mps']):.2f} m/s", f"and travelled {float(test['braking_travel_m']):.2f} m."], 18, RED, "Demi", 320)
    d.lines(594, 318, ["At μ = 0.64 the rover stopped", "on the same slope."], 18, GOLD, "Demi", 320)
    d.lines(594, 399, ["All five low-grip descents failed.", "The rover parked in the other", "55 controlled trials."], 18, INK, width=320)
    d.end("Source   SELENE 5 traction tests at a 0.60 m/s speed command. The contact model uses assumed surface properties.")

    d.start("The controller requested a stop in all 25 fault tests",
            "The offline supervisor checked for faults every 50 ms. The simulation tested each fault five times.")
    d.image("fault", (39, 195, 727, 396), 36, 151, 547)
    d.text(608, 189, "200 ms", 39, MINT, "Strong", 299)
    d.lines(608, 224, ["The longest delay occurred", "when commands or inertial", "sensor readings went missing."], width=303)
    d.lines(608, 328, ["All 25 runs ended at rest after", "two more simulated seconds."], width=303)
    d.lines(608, 410, ["These tests ran in one process.", "They bypassed ROS 2 transport."], 17, GOLD, "Demi", 303)
    d.end("Source   SELENE 5 offline fault tests on Connecting ridge. Delay measures time to a zero command, before braking ends.")

    d.start("A stop command needs a motion check",
            "The controller can request zero speed even when the ground offers too little grip to stop.")
    d.image("close", (514, 145, 744, 442), 450, 134, 510)
    d.text(46, 169, "Before descent", 22, MINT, "Strong", 394)
    d.lines(46, 203, ["Reject slopes where the available grip", "cannot hold the rover at rest."], width=391)
    d.text(46, 284, "During braking", 22, MINT, "Strong", 394)
    d.lines(46, 318, ["Check ground speed independently of", "wheel rotation to detect sliding."], width=391)
    d.text(46, 399, "Next test", 22, MINT, "Strong", 394)
    d.lines(46, 433, ["Measure stopping distance on known", "surfaces with real communication delays."], width=391)
    d.end("Source   SELENE 5 simulation results. Physical traction and hardware stopping distance still require measurement.")

    assert d.page == 10
    d.pdf.save()
    print(f"Wrote {OUTPUT.name} with {d.page} pages.")


if __name__ == "__main__":
    main()
