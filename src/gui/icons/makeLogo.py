#!/usr/bin/env python3
# Draws the stereo deflectometry logo as SVG: the Zernike polynomial of OSA/ANSI index 3 (n = 2, m = -2, oblique
# astigmatism, sqrt(6) rho^2 sin 2 theta) as a horizontal saddle on the unit disk in perspective, and a ray reflected
# off it. The ray is drawn in the picture: it touches the surface below the saddle point, where the drawn surface
# normal leans a little, and its two legs mirror each other about that normal.
# Usage: makeLogo.py output.svg [key=value ...], see P below.
#   makeLogo.py logo.svg                         the logo
#   makeLogo.py logo-small.svg small=1 rayWidth=12  for icons of 48 pixels and less: no mesh lines, a thicker ray
# The PNG icons are these rendered with Qt's SVG renderer (QSvgRenderer) on a transparent background.

import sys
import numpy as np

# key=value arguments after the file name override these.
# Angles in degrees. hitDown: where the ray touches, from the saddle point (0) down to the lowest point of the
# smallest mesh circle (1), in the picture. inAngle: the incoming leg's descent below the horizontal, in the picture.
# rayLength: the bouncing leg's length up to the arrow tip, relative to the drawn disk's width. inRatio: the incoming
# leg's length relative to the bouncing one's.
P = dict(amplitude=0.42, elevation=34., azimuth=-30., distance=4.2, hitDown=0.5, inAngle=64., rayLength=0.67,
         inRatio=0.75, rayWidth=10., mesh=1., small=0.)
for arg in sys.argv[2:]:
    key, value = arg.split('=')
    P[key] = float(value)

SIZE = 512
AMPLITUDE = P['amplitude']            # height of the lobes at the rim, relative to the radius
ELEVATION = np.radians(P['elevation'])
AZIMUTH = np.radians(P['azimuth'])    # turns the view off the lobe diagonal, for depth
DISTANCE = P['distance']              # camera distance in radii, sets the perspective
LIGHT = np.array([-0.45, -0.35, 0.82])

def height(x, y):
    return 2. * AMPLITUDE * x * y   # AMPLITUDE * rho^2 * sin 2 theta: the up lobes are along x = y

def normal(x, y):
    n = np.array([-2. * AMPLITUDE * y, -2. * AMPLITUDE * x, 1.])
    return n / np.linalg.norm(n)

# The camera: the up lobes left and right, the down lobes front and back.
lobe = np.array([1., 1., 0.]) / np.sqrt(2.)            # an up lobe
away = np.array([-1., 1., 0.]) / np.sqrt(2.)           # a down lobe, the far one
rot = np.array([[np.cos(AZIMUTH), -np.sin(AZIMUTH), 0.], [np.sin(AZIMUTH), np.cos(AZIMUTH), 0.], [0., 0., 1.]])
right = rot @ lobe
forward = rot @ away
up = np.array([0., 0., 1.])
eye = DISTANCE * (np.cos(ELEVATION) * -forward + np.sin(ELEVATION) * up) + np.array([0., 0., 0.02])
viewZ = -eye / np.linalg.norm(eye)
viewX = np.cross(viewZ, up); viewX /= np.linalg.norm(viewX)
viewY = np.cross(viewX, viewZ)

def project(p):
    d = np.asarray(p) - eye
    z = d @ viewZ
    return np.array([d @ viewX / z, d @ viewY / z]), z

# Surface mesh on a polar grid.
RINGS, SECTORS = 28, 144  # mesh lines on rings 0.25, 0.5, 0.75 and radials every 30 degrees from 45
if P['small'] > 0.:
    RINGS, SECTORS = 14, 72  # no mesh lines, and only rasterized small
MESH_RINGS = {7, 14, 21}
quads = []
for i in range(RINGS):
    for j in range(SECTORS):
        r0, r1 = i / RINGS, (i + 1) / RINGS
        t0, t1 = 2 * np.pi * j / SECTORS, 2 * np.pi * (j + 1) / SECTORS
        corners = [(r0, t0), (r1, t0), (r1, t1), (r0, t1)]
        pts3 = [np.array([r * np.cos(t), r * np.sin(t), height(r * np.cos(t), r * np.sin(t))]) for r, t in corners]
        rm, tm = (r0 + r1) / 2, (t0 + t1) / 2
        xm, ym = rm * np.cos(tm), rm * np.sin(tm)
        edges = []  # the quad's edges on mesh lines, corner index pairs
        if i in MESH_RINGS:
            edges.append((3, 0))
        if i + 1 in MESH_RINGS:
            edges.append((1, 2))
        if j % 12 == 6:
            edges.append((0, 1))
        if (j + 1) % 12 == 6:
            edges.append((2, 3))
        quads.append([pts3, xm, ym, edges, (i, j)])

# Colours: deep blue in the valleys, light cyan on the lobes.
LOW = np.array([10, 34, 88]) / 255.
MID = np.array([52, 118, 196]) / 255.
HIGH = np.array([196, 240, 255]) / 255.

def baseColour(z):
    s = np.clip(z / AMPLITUDE, -1., 1.)
    return MID + (HIGH - MID) * s if s >= 0 else MID + (MID - LOW) * s

light = LIGHT / np.linalg.norm(LIGHT)

def shade(x, y):
    n = normal(x, y)
    c = baseColour(height(x, y))
    diffuse = max(0., n @ light)
    toEye = eye - np.array([x, y, height(x, y)]); toEye /= np.linalg.norm(toEye)
    half = light + toEye; half /= np.linalg.norm(half)
    specular = max(0., n @ half) ** 40
    rgb = c * (0.70 + 0.40 * diffuse) + 0.25 * specular
    return np.clip(rgb, 0., 1.)

def hexColour(rgb):
    return '#%02x%02x%02x' % tuple(int(round(255 * v)) for v in rgb)

# Projection to the SVG box: fit the disk and the ray with a margin.
def collect():
    pts = []
    for t in np.linspace(0, 2 * np.pi, 200):
        x, y = np.cos(t), np.sin(t)
        pts.append(project([x, y, height(x, y)])[0])
    return pts

# The ray, in the picture plane (projected coordinates, y up). It touches straight below the saddle point, hitDown of
# the way to the lowest point of the smallest mesh circle. The drawn normal there is the projection of the surface
# normal of the surface point drawn at the touch point. The incoming leg descends at inAngle to the right, and the
# bouncing leg is its mirror image about the drawn normal, so the picture obeys the law of reflection.
def surfacePoint(x, y):
    return np.array([x, y, height(x, y)])

saddle2 = project(surfacePoint(0., 0.))[0]
ring2 = [project(surfacePoint(0.25 * np.cos(t), 0.25 * np.sin(t)))[0] for t in np.linspace(0., 2. * np.pi, 1441)]
ringBottom2 = min(ring2, key=lambda p: p[1])
hit2 = np.array([saddle2[0], saddle2[1] + P['hitDown'] * (ringBottom2[1] - saddle2[1])])
xy = np.zeros(2)  # the surface point drawn at hit2, by Newton's method on the projection
for _ in range(50):
    miss = project(surfacePoint(*xy))[0] - hit2
    if np.linalg.norm(miss) < 1e-13:
        break
    jacobian = np.empty((2, 2))
    for k in range(2):
        step = np.zeros(2)
        step[k] = 1e-6
        jacobian[:, k] = (project(surfacePoint(*(xy + step)))[0] - project(surfacePoint(*(xy - step)))[0]) / 2e-6
    xy -= np.linalg.solve(jacobian, miss)
hit = surfacePoint(*xy)
normal2 = project(hit + 1e-4 * normal(*xy))[0] - hit2
normal2 /= np.linalg.norm(normal2)
inAngle = np.radians(P['inAngle'])
dIn2 = np.array([np.cos(inAngle), -np.sin(inAngle)])
dOut2 = dIn2 - 2. * (dIn2 @ normal2) * normal2
rim2 = np.array(collect())
length = P['rayLength'] * (rim2[:, 0].max() - rim2[:, 0].min())
start2 = hit2 - P['inRatio'] * length * dIn2
end2 = hit2 + length * dOut2

small = P['small'] > 0.

# The touch point is in the horizontal middle of the picture, and the picture's height is centred.
allPts = np.vstack([rim2, start2, end2])
lo, hi = allPts.min(axis=0), allPts.max(axis=0)
halfWidth = np.max(np.abs(allPts[:, 0] - hit2[0]))
margin = 0.07 if not small else 0.04
scale = (1. - 2. * margin) * SIZE / max(2. * halfWidth, hi[1] - lo[1])
centre = np.array([hit2[0], (lo[1] + hi[1]) / 2.])

UNIT = 10  # SVG user units per pixel of SIZE, so the coordinates are integers

def toSvg(p2):
    return UNIT * np.array([SIZE / 2 + (p2[0] - centre[0]) * scale, SIZE / 2 - (p2[1] - centre[1]) * scale])

def fmt(p):
    return '%d,%d' % (round(p[0]), round(p[1]))

out = []
out.append('<?xml version="1.0" encoding="UTF-8"?>')
out.append('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">'
           % (SIZE, SIZE, UNIT * SIZE, UNIT * SIZE))
out.append('  <title>Stereo deflectometry</title>')
out.append('  <desc>Zernike polynomial OSA/ANSI index 3 (oblique astigmatism) with a reflected ray</desc>')

# Which quads face the eye. Seen from above, a height field hides the ones facing away behind the others, so they are
# left out. The outline runs along the rim and along the fold between facing and turned-away quads.
def faces(q):
    centre3 = np.mean(q[0], axis=0)
    return normal(q[1], q[2]) @ (eye - centre3) > 0.

facing = {tuple(q[4]): faces(q) for q in quads}
outlineWidth = 6.0 if small else 4.0
for q in quads:
    i, j = q[4]
    q.append([])  # outline edges
    if not facing[(i, j)]:
        continue
    if i == RINGS - 1:
        q[5].append((1, 2))
    if i > 0 and not facing[(i - 1, j)]:
        q[5].append((3, 0))
    if i < RINGS - 1 and not facing[(i + 1, j)]:
        q[5].append((1, 2))
    if not facing[(i, (j - 1) % SECTORS)]:
        q[5].append((0, 1))
    if not facing[(i, (j + 1) % SECTORS)]:
        q[5].append((2, 3))

# Surface: painter's order, far quads first. Each quad draws its mesh and outline edges after its fill, so nearer quads
# hide them where the surface hides itself. A shared edge is drawn again by the later quad, on top of its seam.
mesh = P['mesh'] > 0. and not small
order = sorted([q for q in quads if facing[tuple(q[4])]], key=lambda q: -np.mean([project(p)[1] for p in q[0]]))
# Quads set their colour for the fill and for the stroke that closes the seams; Qt's SVG renderer doesn't take
# currentColor from a per-element color. The line styles come from classes.
out.append('  <style>.m{stroke:#e8f8ff;stroke-opacity:.35;stroke-width:%d}.o{stroke:#0c1f45;stroke-width:%d}</style>'
           % (round(1.5 * UNIT), round(outlineWidth * UNIT)))
out.append('  <g stroke-linejoin="round" stroke-linecap="round" stroke-width="%d">' % round(0.9 * UNIT))
for pts3, xm, ym, edges, index, outlineEdges in order:
    colour = hexColour(shade(xm, ym))
    corners = [toSvg(project(p)[0]) for p in pts3]
    out.append('<polygon points="%s" fill="%s" stroke="%s"/>' % (' '.join(fmt(c) for c in corners), colour, colour))
    for cls, list_ in (('m', edges if mesh else []), ('o', outlineEdges)):
        for a, b in list_:
            out.append('<path class="%s" d="M%sL%s"/>' % (cls, fmt(corners[a]), fmt(corners[b])))
out.append('  </g>')


# The ray with an arrowhead, dark outline under amber.
s2, h2, e2 = toSvg(start2), toSvg(hit2), toSvg(end2)
tangent = np.array([dOut2[0], -dOut2[1]])  # SVG y points down
side = np.array([-tangent[1], tangent[0]])
width = UNIT * (2.5 * P['rayWidth'] if small else P['rayWidth'])
headLength, headWidth = (3.0 * width, 2.4 * width)
tip = e2
base = tip - headLength * tangent
shaftEnd = base + 0.3 * headLength * tangent
head = [tip, base + headWidth / 2 * side, base - headWidth / 2 * side]
path = 'M %s L %s L %s' % (fmt(s2), fmt(h2), fmt(shaftEnd))
outline = 0.55 * width
out.append('  <g stroke-linejoin="round" stroke-linecap="round">')
out.append('    <path d="%s" fill="none" stroke="#3a1600" stroke-width="%d"/>' % (path, round(width + 2 * outline / 1.6)))
out.append('    <polygon points="%s" fill="#3a1600" stroke="#3a1600" stroke-width="%d"/>'
           % (' '.join(fmt(p) for p in head), round(2 * outline / 1.6)))
out.append('    <path d="%s" fill="none" stroke="#ffa31a" stroke-width="%d"/>' % (path, round(width)))
out.append('    <polygon points="%s" fill="#ffa31a"/>' % ' '.join(fmt(p) for p in head))
out.append('  </g>')
out.append('</svg>')

with open(sys.argv[1], 'w') as f:
    f.write('\n'.join(out) + '\n')
lean = np.degrees(np.arctan2(normal2[0], normal2[1]))
print('touch point %s on the surface, drawn normal leaning %.1f degrees %s, bouncing leg rising %.1f degrees'
      % (np.round(hit, 3), abs(lean), 'right' if lean > 0 else 'left', np.degrees(np.arctan2(dOut2[1], dOut2[0]))))
