"""Build the shared URDF used by smimport and robot_state_publisher."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

DEST = Path(__file__).parent / 'src/selene_ros/urdf/selene.urdf'
ANG = math.pi / 2
C = {'body': '.82 .85 .87 1', 'arm': '.95 .68 .20 1',
     'rim': '.19 .22 .26 1', 'hub': '.42 .48 .53 1'}


def vec(xs):
    return ' '.join(f'{x:.12g}' for x in xs)


def inertia(link, mass, diag, center=(0, 0, 0), cross=0.):
    inert = ET.SubElement(link, 'inertial')
    ET.SubElement(inert, 'origin', xyz=vec(center))
    ET.SubElement(inert, 'mass', value=str(mass))
    x, y, z = diag
    ET.SubElement(inert, 'inertia', ixx=str(x), iyy=str(y), izz=str(z),
                  ixy='0', ixz=str(cross), iyz='0')


def part(link, center, pitch, shape, color):
    for role in ('visual', 'collision'):
        p = ET.SubElement(link, role)
        cylinder = len(shape) == 2
        ET.SubElement(p, 'origin', xyz=vec(center), rpy=vec((ANG if cylinder else 0, pitch, 0)))
        geom = ET.SubElement(p, 'geometry')
        if cylinder:
            ET.SubElement(geom, 'cylinder', radius=str(shape[0]), length=str(shape[1]))
        else:
            ET.SubElement(geom, 'box', size=vec(shape))
        if role == 'visual':
            ET.SubElement(p, 'material', name=color)


def box_diag(mass, shape):
    x, y, z = shape
    return [mass * q / 12 for q in (y*y + z*z, x*x + z*z, x*x + y*y)]


def arm(link, mass, segments, y):
    # Uniform-density rectangular bars. Rotate principal inertia tensors,
    # then translate each to the compound centre of mass.
    lengths = [math.hypot(x, z) for x, z in segments]
    weights = [mass * length / sum(lengths) for length in lengths]
    x0, z0 = [sum(p[i]*w/2 for p,w in zip(segments, weights))/mass for i in (0, 1)]
    ixx = iyy = izz = ixz = 0.
    for (x,z), weight, length in zip(segments, weights, lengths):
        size = (length, .022, .032)
        part(link, (x/2,y,z/2), -math.atan2(z,x), size, 'arm')
        a,b,c = box_diag(weight, size)
        dx,dz = x/2-x0,z/2-z0
        ixx += (a*x*x + c*z*z)/length**2 + weight*dz*dz
        iyy += b + weight*(dx*dx + dz*dz)
        izz += (a*z*z + c*x*x)/length**2 + weight*dx*dx
        ixz += (a-c)*x*z/length**2 - weight*dx*dz
    inertia(link, mass, (ixx,iyy,izz), (x0, y, z0), ixz)


def build():
    robot = ET.Element('robot', name='selene')
    for name, rgba in C.items():
        ET.SubElement(ET.SubElement(robot, 'material', name=name), 'color', rgba=rgba)

    def connect(name, parent, child, xyz, mode='fixed', axis=(0,1,0), bound=.55):
        j = ET.SubElement(robot, 'joint', name=name, type=mode)
        ET.SubElement(j, 'parent', link=parent)
        ET.SubElement(j, 'child', link=child)
        ET.SubElement(j, 'origin', xyz=vec(xyz))
        if mode != 'fixed':
            ET.SubElement(j, 'axis', xyz=vec(axis))
            if mode == 'continuous':
                ET.SubElement(j, 'limit', effort='.95', velocity='8')
            else:
                ET.SubElement(j, 'limit', lower=str(-bound), upper=str(bound), effort='15', velocity='1.8')
        return ET.SubElement(robot, 'link', name=child)

    body = ET.SubElement(robot, 'link', name='base_link')
    shape = (.60, .42, .20)
    part(body, (0,0,0), 0, shape, 'body')
    inertia(body, 18., box_diag(18., shape))
    for side, sign in [('left', 1), ('right', -1)]:
        rocker, bogie = side + '_rocker', side + '_bogie'
        r = connect(rocker+'_joint', 'base_link', rocker, (0,.29*sign,0), 'revolute')
        arm(r, 1., [(.4,-.2), (-.2,-.1)], -.068*sign)
        b = connect(bogie+'_joint', rocker, bogie, (-.2,0,-.1), 'revolute')
        arm(b, .6, [(.2,-.1),(-.2,-.1)], -.057*sign)
        for pos, x in [('front', .4), ('middle', .2), ('rear', -.2)]:
            tag = side + '_' + pos
            parent = rocker if pos == 'front' else bogie
            center = (x,0,-.2 if pos == 'front' else -.1)
            steering = pos != 'middle'
            hub = connect(tag+('_steer' if steering else '_hub_fixed'), parent,
                          tag+'_hub', center, 'revolute' if steering else 'fixed', (0,0,1), .75)
            dims = (.032,.018,.060)
            part(hub, (0,-sign*.056,0), 0, dims, 'hub')
            inertia(hub, .2, box_diag(.2, dims), (0,-sign*.056,0))
            wheel = connect(tag+'_spin', tag+'_hub', tag+'_wheel', (0,0,0), 'continuous')
            r, w, m = .14, .09, .8
            part(wheel, (0,0,0), 0, (r,w), 'rim')
            i = m*(3*r*r+w*w)/12
            inertia(wheel, m, (i, m*r*r/2, i))
    for key, pose in [('imu',(0,0,.10)),('lidar',(.18,0,.18)),('landmark',(0,0,.16))]:
        connect(key+'_mount', 'base_link', key+'_link', pose)
    ET.indent(robot, space='  ')
    return ET.tostring(robot, encoding='unicode', xml_declaration=True)+'\n'


if __name__ == '__main__':
    DEST.write_text(build())
