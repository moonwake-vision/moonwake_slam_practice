"""Corridor A sampling and temporary MVSim overlays. Coordinates are in metres."""
import math
import random
import xml.etree.ElementTree as ET
from collections import deque

RADIUS = 0.15
PARK = [(100., 100.), (102., 100.)]  # outside the 30 m LiDAR range


def free_space(root):
    # Transform each sample into the local frame of each rectangular fixture.
    boxes = []
    for block in root.findall('block'):
        x, y, angle = map(float, block.findtext('init_pose').split())
        angle = math.radians(angle)
        pts = [tuple(map(float, p.text.split())) for p in block.findall('shape/pt')]
        xs, ys = zip(*pts)
        if len(set(xs)) != 2 or len(set(ys)) != 2 or len(set(pts)) != 4:
            raise ValueError('Expected rectangular Corridor A fixtures')
        boxes.append((x, y, math.cos(angle), math.sin(angle), min(xs), max(xs), min(ys), max(ys)))

    def clearance(i, j):
        nearest = math.inf
        for x, y, c, s, left, right, bottom, top in boxes:
            dx, dy = i / 10 - x, j / 10 - y
            u, v = dx * c + dy * s, dy * c - dx * s
            nearest = min(nearest, math.hypot(max(0, left-u, u-right), max(0, bottom-v, v-top)))
        return nearest

    floor = root.find("element[@class='horizontal_plane']")
    limits = [float(floor.findtext(k)) for k in ('x_min', 'x_max', 'y_min', 'y_max')]
    queue = deque([(0, 0)])
    seen = set()
    candidates = []
    while queue:
        i, j = queue.popleft()
        if (i, j) in seen:
            continue
        seen.add((i, j))
        if not (limits[0] < i/10 < limits[1] and limits[2] < j/10 < limits[3]):
            continue
        gap = clearance(i, j)
        if gap < 0.22:  # chassis + wheel envelope and half a grid step
            continue
        if gap >= 0.40:
            candidates.append((i/10, j/10))
        queue.extend([(i+1, j), (i-1, j), (i, j+1), (i, j-1)])
    return candidates


class Course:
    def __init__(self, root, seed, random_spawn):
        self.points = free_space(root)
        self.rng = random.Random(seed)
        self.random_spawn = random_spawn

    def target(self, origin, clearance=2., other=None):
        choices = [p for p in self.points if math.dist(p, origin) >= clearance
                   and (other is None or math.dist(p, other) >= 2)]
        if not choices:
            raise ValueError('No reachable goal with sufficient clearance')
        return self.rng.choice(choices)

    def start(self):
        xy, yaw = (0., 0.), 0.
        if self.random_spawn:
            xy = self.rng.choice(self.points)
            yaw = self.rng.uniform(-math.pi, math.pi)
        return xy, yaw, {0: self.target(xy)}

    def pair(self, previous, tolerance):
        # Keep the seed reproducible regardless of the precise stopping point.
        first = self.target(previous, 2 + tolerance)
        return {0: first, 1: self.target(previous, 2 + tolerance, first)}


def sphere_mesh(folder):
    # Explicit visual mesh keeps the sensor surface independent of Box2D's polygon.
    mesh = folder / 'ball.obj'
    (folder / 'ball.mtl').write_text('newmtl red\nKa 0.4 0 0\nKd 1 0.02 0.02\n')
    lines = ['mtllib ball.mtl', 'usemtl red']
    n = 24
    for j in range(13):
        lat = math.pi * (j / 12 - 0.5)
        r = RADIUS * math.cos(lat)
        for i in range(n):
            a = math.tau * i / n
            lines.append(f'v {r*math.cos(a)} {r*math.sin(a)} {RADIUS*(1+math.sin(lat))}')
    for j in range(12):
        for i in range(n):
            a, b = j*n + i + 1, j*n + (i+1) % n + 1
            if j:
                lines.append(f'f {a} {b} {a+n}')
            if j < 11:
                lines.append(f'f {b} {b+n} {a+n}')
    mesh.write_text('\n'.join(lines) + '\n')
    return mesh


def overlay(source, folder, start):
    root = ET.parse(source).getroot()
    for include in root.findall('include'):
        include.set('file', str((source.parent / include.get('file')).resolve()))
    (x, y), yaw, goals = start
    root.find("vehicle[@name='training_bot']/init_pose").text = f'{x} {y} {math.degrees(yaw)}'
    mesh = sphere_mesh(folder)
    for slot, parked in enumerate(PARK):
        x, y = goals.get(slot, parked)
        block = ET.SubElement(root, 'block', name=f'goal_{slot}')
        ET.SubElement(block, 'init_pose').text = f'{x} {y} 0'
        ET.SubElement(block, 'static').text = 'true'
        ET.SubElement(block, 'zmin').text = '0'
        ET.SubElement(block, 'zmax').text = str(2 * RADIUS)
        shape = ET.SubElement(block, 'shape')
        for i in range(8):
            angle = math.tau * i / 8
            ET.SubElement(shape, 'pt').text = f'{RADIUS*math.cos(angle)} {RADIUS*math.sin(angle)}'
        ET.SubElement(ET.SubElement(block, 'visual'), 'model_uri').text = str(mesh)
    path = folder / 'navigation.world.xml'
    ET.ElementTree(root).write(path)
    return path
