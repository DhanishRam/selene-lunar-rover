"""Optional smooth-wheel soil sensitivity, adapted from NASA NTRS 20220010732.

The parameter values are illustrative (Table 1), not estimates from LOLA.
Run after the main reduced-plant validation. No tuning or site data are used.
"""
from dataclasses import dataclass
from pathlib import Path
import argparse
import math

from physics5 import MASS, GRAVITY, ROOT, R, Rover, write_trace


@dataclass(frozen=True)
class Soil:
    # Fixed n=1 case. K_phi follows Table 1 rather than the text on page 3.
    phi_deg: float = 35.
    kc: float = 1400.              # N/m^2
    kphi: float = 820000.         # N/m^3
    cohesion: float = 170.        # Pa
    shear_length: float = .018    # m
    width: float = .09            # m

    def __post_init__(self):
        if not (0 < self.phi_deg < 90 and self.kc >= 0 and self.kphi > 0
                and self.cohesion >= 0 and self.shear_length > 0 and self.width > 0):
            raise ValueError("Nonphysical soil parameters")

    def footprint(self, load):
        if load <= 0.:
            return 0., 0.
        depth = (1.5*load/((self.kc+self.width*self.kphi)*math.sqrt(2*R)))**(2/3)
        if depth >= R:
            raise ValueError("Pressure-sinkage law exceeded shallow-contact regime")
        return depth, R*math.acos(1-depth/R)

    def static_limit(self, load):
        _, length = self.footprint(load)
        return self.width*length*self.cohesion+load*math.tan(math.radians(self.phi_deg))

    def shear(self, load, slip):
        """Force and compaction drag magnitudes in N. Feed absolute slip."""
        z, length = self.footprint(load)
        ratio = slip*length/self.shear_length
        # The series avoids cancellation at small positive slip.
        growth = ratio*(.5-ratio/6) if ratio < 1e-5 else 1+math.expm1(-ratio)/ratio
        limit = self.width*length*self.cohesion+load*math.tan(math.radians(self.phi_deg))
        return limit*growth, .5*(self.kc+self.width*self.kphi)*z*z


def check_law():
    soil = Soil()
    assert soil.shear(0.,1.) == (0.,0.)
    loads = [1., MASS*GRAVITY/6, 15.]
    for w in loads:
        capacity = soil.static_limit(w)
        forces = [soil.shear(w,s)[0] for s in (0.,1e-9,.01,.1,.5,1.)]
        assert forces == sorted(forces) and forces[0] == 0. and forces[-1] < capacity
        rc = soil.shear(w,.1)[1]
        independent = .85854*(w**4/((soil.kc+soil.width*soil.kphi)*(2*R)**2))**(1/3)
        assert abs(rc-independent)/rc < 2e-5
    assert all(soil.footprint(a)[0] < soil.footprint(b)[0] for a,b in zip(loads,loads[1:]))


def bench():
    check_law()
    rows = []
    for grade in (0,5,10):
        for phi in (30,35,40):
            soil = Soil(phi_deg=phi)
            p = Rover(lambda x,y: x*math.tan(math.radians(grade)),soil=soil)
            for _ in range(120):
                p.step(.6,0.)
            speed = p.speed
            mean_slip = sum(abs(w.slip) for w in p.wheels)/6
            max_sink = max(soil.footprint(w.normal)[0] for w in p.wheels)
            for _ in range(60):
                p.step(0.,0.)
            rows.append(dict(grade_deg=grade,phi_deg=phi,cruise_mps=speed,
                             mean_abs_slip_at_6s=mean_slip,max_sinkage_m_at_6s=max_sink,
                             end_x_m=p.x,used_Wh=.75-p.wh,parked=int(p.parked)))
    return rows


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out",type=Path,default=ROOT/"results/v5")
    args=cli.parse_args()
    write_trace(args.out/"physics-soil.csv",bench())
