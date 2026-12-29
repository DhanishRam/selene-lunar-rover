"""Rebuild the three-page technical brief. Run python tools/report4.py with ReportLab."""
import csv
import json
from reportlab import rl_config
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4
from reportlab.lib.utils import simpleSplit
from reportlab.pdfgen.canvas import Canvas
from audit_v4 import BASE, evaluate, load

W, H = A4
L, R = 44, W - 44
AREA = R - L
INK = '#14323C'
TEAL = '#086764'
SLATE = '#415E65'
MINT = '#7CF4D5'
GOLD = '#FFCE7A'
PAPER = '#FAFAF5'
LINE = '#C5D6D1'
BOLD, REG = 'Helvetica-Bold', 'Helvetica'


def text(x, top, value, size=11, color=INK, font=REG, align='left'):
    pdf.setFillColor(HexColor(color))
    pdf.setFont(font, size)
    draw = dict(left=pdf.drawString, right=pdf.drawRightString, center=pdf.drawCentredString)
    draw[align](x, H - top, str(value))


def line(x1, y1, x2, y2, color=LINE, weight=.7):
    pdf.setStrokeColor(HexColor(color))
    pdf.setLineWidth(weight)
    pdf.line(x1, H-y1, x2, H-y2)


def box(x, top, width, height, color):
    pdf.setFillColor(HexColor(color))
    pdf.rect(x, H-top-height, width, height, stroke=0, fill=1)


def dot(x, y, radius, color):
    pdf.setFillColor(HexColor(color))
    pdf.circle(x, H-y, radius, fill=1, stroke=0)


def para(top, value, x=L, width=AREA, size=11.3, leading=15.7, color=SLATE, end=None):
    lines = simpleSplit(value, REG, size, width)
    for i, s in enumerate(lines):
        text(x, top + i * leading, s, size, color)
    bottom = top + (len(lines)-1)*leading
    if end is not None and bottom > end:
        raise ValueError(f'Overflow at {bottom:.1f}, limit {end}. {value[:48]}')
    return bottom


def page(number, section, title, source):
    box(0, 0, W, H, PAPER)
    dot(L+11, 40, 10, INK)
    pdf.saveState()
    pdf.translate(L+11, H-40)
    pdf.rotate(23)
    for color, weight in [(PAPER, 2.8), (TEAL, 1.15)]:
        pdf.setStrokeColor(HexColor(color))
        pdf.setLineWidth(weight)
        pdf.ellipse(-15, -3.5, 15, 3.5)
    pdf.restoreState()
    text(L+34, 45, 'S E L E N E   4.0', 13, INK, BOLD)
    text(R, 44, section, 10, TEAL, BOLD, 'right')
    line(L, 62, R, 62)
    text(L, 105, title, 27, INK, BOLD)
    line(L, 783, R, 783)
    text(L, 801, source, 8.5, SLATE)
    text(R, 801, f'{number} / 3', 9, TEAL, BOLD, 'right')
    pdf.bookmarkPage(section)
    pdf.addOutlineEntry(title, section)


def table(top, rows, widths, step=25):
    for n, row in enumerate(rows):
        y = top + n*step
        if not n:
            box(L, y, AREA, step, INK)
        else:
            line(L, y+step, R, y+step)
        x = L
        for j, (content, w) in enumerate(zip(row, widths)):
            color = PAPER if not n else (TEAL if j == 2 else INK)
            font = BOLD if not n or j == 2 else REG
            assert pdf.stringWidth(content, font, 10.5) < w-12, content
            text(x+9 if not j else x+w-9, y+step/2+3.6, content, 10.5,
                 color, font, 'left' if not j else 'right')
            x += w


def results():
    page(1, 'Technical brief   /   Held-out evaluation', 'Twenty more arrivals on 100 new maps',
         'Data   /   documentation/evidence/v4/fresh-v3.csv and fresh-v4.csv')
    old, new = (load(BASE, 'fresh', v) for v in (3, 4))
    audit = evaluate(BASE, 'fresh')
    assert audit['nonregression'] and audit['fewerMarginBreaches']
    assert len(audit['gained']) == 20 and not audit['lost']
    para(133, 'In a MATLAB simulation of lunar rover navigation, V3 reached 580 of 600 assigned goals and V4 reached all 600. The extra arrivals came on 12 maps, all under combined faults or delayed landmark updates.', end=171)
    rows = [('Scenario', 'V3 arrivals', 'V4 arrivals', 'Gained')]
    for scenario, name in [('obstacle', 'Two barriers'), ('combined', 'Barriers, slip and fix loss'),
                           ('delayed', 'Barriers and delayed fixes')]:
        a, b = [audit['scenarios'][scenario][v]['outcomes']['success'] for v in ('v3','v4')]
        rows.append((name, f'{a} / 200', f'{b} / 200', str(b-a)))
    table(184, rows, [AREA-280, 104, 104, 72])
    para(307, 'V3 had 18 timeouts, one controlled abort and one off-target stop. V4 retained every prior success. Neither version recorded a collision, unsafe restart, detector fallback or moving timeout.', end=341)

    common = [k for k in old if old[k]['outcome']==new[k]['outcome']=='success']
    a, b = audit['paired']['seconds'], audit['paired']['usedWh']
    text(L, 368, f'Completion time on {len(common)} paired arrivals', 17, INK, BOLD)
    x0, y0, side = L+32, 414, 192
    text(L, 396, 'V4 elapsed time (s)', 10, SLATE, BOLD)
    for v in [50, 80, 110, 140, 170]:
        offset = side*(v-50)/120
        line(x0+offset, y0, x0+offset, y0+side)
        line(x0, y0+side-offset, x0+side, y0+side-offset)
        text(x0+offset, y0+side+14, v, 9, SLATE, REG, 'center')
        text(x0-7, y0+side-offset+3, v, 9, SLATE, REG, 'right')
    line(x0, y0+side, x0+side, y0, '#82989A', 1.1)
    for k in common:
        x, y = old[k]['seconds'], new[k]['seconds']
        dot(x0+(x-50)*side/120, y0+(170-y)*side/120, 1.65, TEAL if y <= x else '#B35126')
    text(x0+side/2, 638, 'V3 elapsed time (s)', 10, SLATE, BOLD, 'center')
    x = L + 259
    width = R - x
    for y, data, units, decimals, label in [(414,a,'s',2,'faster'),(488,b,'Wh',4,'less energy')]:
        lo, hi = [-d for d in data['mapBootstrap95'][::-1]]
        text(x, y, f"{-data['meanDelta']:.{decimals}f} {units} {label}", 18, TEAL, BOLD)
        text(x, y+19, f'95% interval   {lo:.{decimals}f} to {hi:.{decimals}f} {units}', 10, SLATE)
        line(x, y+35, R, y+35)
    faster = sum(new[k]['seconds'] < old[k]['seconds'] for k in common)
    para(549, f'Each point represents one drive pair. V4 finished faster in {faster} pairs below the diagonal, tied in two and took longer in 63.', x, width, 10.6, 14, end=590)
    para(607, 'The intervals describe mean savings. We drew 5,000 bootstrap samples of whole maps to keep related drives together.', x, width, 10.6, 14, end=654)
    text(L, 683, 'Clearance at the closest approach', 16, INK, BOLD)
    para(706, 'The smallest swept gap rose from 0.152 m to 0.925 m. One V3 drive fell below the 0.16 m planning margin. Every V4 drive also cleared its stricter, time-varying uncertainty buffer, with at least 0.106 m to spare. These minima cover all 600 drives per version.', end=762)
    pdf.showPage()


def trace():
    recordings = json.loads((BASE.parents[2]/'docs'/'telemetry.js').read_text(
        encoding='utf-8').split(' = ',1)[1].strip().rstrip(';'))
    def find(v):
        return next(d for d in recordings if d['seed']==6111 and d['revision'].startswith(f'SELENE-{v}.')
                    and d['outcome']==('success' if v==4 else 'timeout'))
    new, old = find(4), find(3)
    assert new['blocked']==old['blocked'] and old['plans'][-1]['panel']==new['plans'][-1]['panel']
    # A north-up crop of the measured routes, with equal scale on both axes.
    u = AREA / 37
    x = lambda v: L + (v+.5)*u
    y = lambda v: 189 + (19.5-v)*u
    box(L, 189, AREA, 16*u, INK)
    for j in range(4,20):
        for i, occupied in enumerate(new['blocked'][j]):
            box(x(i)-u/2+.35, y(j)-u/2+.35, u-.7, u-.7, '#46606A' if occupied else '#1A3A44')
    for i,j in new['plans'][-1]['panel']:
        box(x(i)-u*.46, y(j)-u*.46, u*.92, u*.92, '#FF9360')
    for recording, color in [(new, MINT), (old,GOLD)]:
        path = pdf.beginPath()
        path.moveTo(x(new['start'][0]), H-y(new['start'][1]))
        for row in recording['rows']:
            path.lineTo(x(row[3]), H-y(row[4]))
        pdf.setStrokeColor(HexColor(color))
        pdf.setLineJoin(1)
        pdf.setLineWidth(2.6)
        if recording is old:
            pdf.setDash(4,3)
        pdf.drawPath(path)
        pdf.setDash()
        dot(x(row[3]), y(row[4]), 4, color)
    dot(x(2),y(15),3.5,PAPER)
    text(x(2)-9,y(15)-11,'Start',10,PAPER,BOLD)
    text(x(26)-5,y(16)-12,'V3 timeout',10,GOLD,BOLD)
    text(x(31)-12,y(7)+16,'V4 arrival',10,MINT,BOLD)
    line(x(2),y(5),x(7),y(5),PAPER,1.6)
    text(x(4.5),y(5)-6,'5 m',9,PAPER,REG,'center')


def diagnosis():
    page(2, 'Technical brief   /   Regression analysis', 'Why the rover ran out of time',
         'Data   /   documentation/evidence/v4/regression-v3.csv, regression-v4.csv and docs/telemetry.js')
    known = evaluate(BASE,'regression')
    assert len(known['gained'])==5 and not known['lost']
    para(133, 'The original 24 maps exposed five timeouts and two close passes in 144 drives. V4 completed all 144, up from 139, and cleared the 0.16 m margin in both close cases. These development cases are separate from the 100 new maps.', end=171)
    trace()
    para(427, 'Map 6111, combined faults, guarded tree. Orange cells mark detected barriers and grey cells mark surveyed hazards. The dashed V3 trace ends at 165 s. The solid V4 trace reaches the goal in 116.45 s.', size=10, leading=13.4,end=462)
    text(L,487,'Repeated stops and turns consumed the deadline',16,INK,BOLD)
    para(510, 'Four timeouts occurred on map 6111 and one on 6110. V3 stopped to replan after each new scan. It priced turns at 1.25 rad/s while the controller limited yaw requests to 0.30 rad/s. In the drive above, V3 replanned eight times and turned through 26.29 rad. V4 replanned five times and turned through 12.91 rad.',end=568)
    text(L,599,'What changed in navigation',16,INK,BOLD)
    para(623, 'V4 records every observed barrier cell and brakes to replan when the remaining route is threatened. A reverse Bellman search stores energy costs by cell and arrival direction. After a map change, it repairs those costs. Pricing now uses the steering limit and accounts for overlap between turning and forward travel.',end=681)
    para(704, 'The two combined drives on map 6208 had gaps of just 0.099 m and 0.120 m. Tracking error can erode a planned buffer. V4 adds a wider corridor, a position uncertainty allowance and a speed cap near obstacles. The two gaps reached 1.131 m and 1.132 m.',end=761)
    pdf.showPage()


def methods():
    page(3, 'Technical brief   /   Methods and limits', 'How the comparison was run',
         'Protocol   /   documentation/V4-PROTOCOL.md     Evidence   /   documentation/evidence/v4/')
    para(133, 'The study reserved seeds 7401 through 7500 for the final comparison. Each version ran the same three scenarios with two detectors per map. That produced 600 drives per version on 100 distinct landscapes. Repeated drives on a map share terrain and sensor noise streams.',end=174)
    text(L,203,'Conditions held constant',16,INK,BOLD)
    for y, label, body in [
        (229,'Terrain','Each map has 37 by 25 one-metre cells and two hidden barriers. The simulator reports individual barrier cells within 5.3 m. Only observations and survey data guide the rover.'),
        (291,'Faults','The combined case adds wheel slip and landmark loss from 7 to 13 s. The delayed case adds 100 ms of packet latency and loss from 5 to 12 s and 24 to 29 s.'),
        (353,'Detection','Each version uses the fixed rule and the same guarded classifier in separate drives. The tree evaluates the last 0.5 s of readings every 0.25 s and also checks for braking. An alert can slow the rover and change later measurements.'),
        (428,'Budget','Both versions use a 0.05 s tick, 0.86 m/s cruise request, 0.30 rad/s yaw limit and 0.75 Wh at launch. An arrival requires both wheel rates below 0.01 rad/s within 1 m of the goal by 165 s, at least 10% charge and no collision. Aborts and timeouts count as failures.')]:
        text(L,y,label,11.3,TEAL,BOLD)
        para(y,body,L+88,AREA-88,10.8,14.2,end=y+48)
    line(L,494,R,494)
    text(L,524,'Accounting for delayed landmarks',16,INK,BOLD)
    with (BASE/'fix-delay.csv').open(encoding='utf-8') as f:
        row=next(r for r in csv.DictReader(f) if float(r['delayS'])==.1)
    para(548, 'V3 applied landmark fixes at receipt. V4 applies each accepted fix at acquisition and replays up to two seconds of stored motion to the present. The clearance buffer adds the major radius of the filter’s estimated 95% position ellipse to the fixed 0.16 m margin.',end=587)
    para(605, f"On 12 separate development recordings at 100 ms delay, position root mean square error fell from {float(row['naiveRMSE']):.3f} m to {float(row['timedRMSE']):.3f} m. The largest error rose from {float(row['naiveMaxM']):.3f} m to {float(row['timedMaxM']):.3f} m. Only this replay held sensor histories fixed. The mission comparison measures the combined changes.",end=661)
    box(L,664,AREA,103,'#E2EFEB')
    text(L+14,686,'Scope and reproducibility',13,INK,BOLD)
    para(705, 'The generator screens synthetic maps for feasible crossings. These planar simulations use simplified traction and registered obstacles. No hardware was tested. The build, tests and analysis were AI-led with Codex. Run python tools/audit_v4.py from the project root to verify the recorded outcomes and paired intervals.',L+14,AREA-28,10.3,13.7,end=755)
    pdf.showPage()


if __name__ == '__main__':
    rl_config.useA85 = 0  # Keep compressed PDF streams in binary form.
    pdf=Canvas(str(BASE.parents[1]/'SELENE-4.0-report.pdf'),pagesize=A4,invariant=True)
    pdf.setTitle('SELENE 4.0 | Autonomous rover navigation')
    pdf.setAuthor('SELENE project')
    results()
    diagnosis()
    methods()
    pdf.save()
