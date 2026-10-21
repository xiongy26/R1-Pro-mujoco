"""Rounded desk organiser geometry and its balanced carry-handle contract."""
import math
import xml.etree.ElementTree as ET


def rounded_ring(width, depth, radius, segments=8):
    hx, hy = width / 2, depth / 2
    points = []
    for cx, cy, start in ((hx-radius, hy-radius, 0), (-hx+radius, hy-radius, 90),
                           (-hx+radius, -hy+radius, 180), (hx-radius, -hy+radius, 270)):
        for i in range(segments + 1):
            angle = math.radians(start + 90 * i / segments)
            points.append((cx + radius * math.cos(angle), cy + radius * math.sin(angle)))
    return points


def write_rounded_plate(path, width, depth, thickness, radius, bevel):
    layers = [(-thickness/2, bevel), (-thickness/2+bevel, 0),
              (thickness/2-bevel, 0), (thickness/2, bevel)]
    vertices = []
    for z, inset in layers:
        vertices.extend((x, y, z) for x, y in rounded_ring(width-2*inset, depth-2*inset, radius-inset))
    n = len(vertices) // 4
    faces = []
    for level in range(3):
        for i in range(n):
            j = (i+1) % n
            a, b, c, d = level*n+i, level*n+j, (level+1)*n+j, (level+1)*n+i
            faces.extend(((a,b,c), (a,c,d)))
    vertices.extend(((0,0,-thickness/2), (0,0,thickness/2)))
    for i in range(n):
        j = (i+1) % n
        faces.extend(((4*n,j,i), (4*n+1,3*n+i,3*n+j)))
    path.write_text('# Rounded printable organiser panel\n' +
                    ''.join(f'v {x:.7f} {y:.7f} {z:.7f}\n' for x,y,z in vertices) +
                    ''.join(f'f {a+1} {b+1} {c+1}\n' for a,b,c in faces))


def build_rack(root, world, position, props_dir):
    cream, edge = '.91 .885 .83 1', '.82 .79 .72 1'
    for name, color in [('rack_polymer',cream),('rack_polymer_trim',edge)]:
        ET.SubElement(root.find('asset'), 'material', name=name, rgba=color,
                      specular='.08', shininess='.12', reflectance='0')
    for name, dimensions in [('rack_tray', (.36,.50,.006,.025,.001)),
                              ('rack_grip', (.044,.20,.036,.010,.004))]:
        write_rounded_plate(props_dir / (name+'.obj'), *dimensions)
        ET.SubElement(root.find('asset'), 'mesh', name=name, file='props/'+name+'.obj')
    body = ET.SubElement(world, 'body', name='printed_shelf', pos=' '.join(map(str,position)))
    ET.SubElement(body, 'freejoint', name='printed_shelf_joint')
    def geom(name, kind, *, mass, color=cream, **attributes):
        return ET.SubElement(body, 'geom', name=name, type=kind, rgba=color, mass=str(mass),
                             material='rack_polymer' if color==cream else 'rack_polymer_trim', **attributes)
    for z in (-.12, 0):
        geom(f'printed_shelf_deck_{z}', 'mesh', mesh='rack_tray', pos=f'0 0 {z}', mass=.33)
        ring=rounded_ring(.348,.488,.019,segments=4)
        for i,(a,b) in enumerate(zip(ring,ring[1:]+ring[:1])):
            geom(f'printed_shelf_rim_{z}_{i}', 'capsule', size='.004',
                 fromto=f'{a[0]} {a[1]} {z+.007} {b[0]} {b[1]} {z+.007}', mass=.0008)
    for side in (-1,1):
        ring=rounded_ring(.332,.090,.016,segments=4)
        for i,(a,b) in enumerate(zip(ring,ring[1:]+ring[:1])):
            geom(f'printed_shelf_side_{side}_{i}', 'capsule', size='.012',
                 fromto=f'{a[0]} {side*.238} {a[1]-.06} {b[0]} {side*.238} {b[1]-.06}',
                 mass=.006, color=edge)
        geom(f'printed_shelf_grip_mount_{side}', 'capsule', size='.010',
             fromto=f'-.07 {side*.099} .010 -.07 {side*.099} .12', mass=.015, color=edge)
        geom(f'printed_shelf_grip_foot_{side}', 'capsule', size='.010',
             fromto=f'-.07 {side*.099} .010 -.036 {side*.099} .010', mass=.006, color=edge)
    # The fingers enter from the front and close vertically around this crossbar.
    geom('printed_shelf_geom', 'box', pos='-.07 0 .12', size='.018 .09 .018',
         mass=.025, color=edge, group='3', friction='3 .08 .04', condim='6', priority='1',
         solref='.002 1', solimp='.995 .999 .001')
    geom('printed_shelf_grip_visual', 'mesh', mesh='rack_grip', pos='-.07 0 .12',
         mass=0, color=edge, contype='0', conaffinity='0', group='2')
    return {'name':'printed_shelf','label':'双层置物架','area':'printer',
            'pos':position,'target':[1.98,1.65,.873], 'size':[.018,.09],
            'graspHeight':.12,'graspOffset':[-.07,0,0],
            'rotation':[0,0,-1,-1,0,0,0,1,0], 'gripOpen':.035,'close':.004,
            'approachOffset':[-.12,0,0]}
