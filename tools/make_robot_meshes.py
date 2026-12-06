#!/usr/bin/env python3
"""Gera as malhas COLLADA (.dae) do robô da Atividade 1.

As malhas são formas simples (prisma octogonal, cilindros e esfera) com
normais por face e material próprio. Elas são usadas como <visual> no SDF
do pacote model_description; as colisões continuam sendo primitivas.

Uso:
    python3 tools/make_robot_meshes.py
    python3 tools/make_robot_meshes.py --out /caminho/para/meshes
"""

import argparse
import math
from pathlib import Path

Color = tuple


def normalize(v):
    n = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    if n < 1e-12:
        return (0.0, 0.0, 1.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def add_triangle(tris, a, b, c):
    """Adiciona um triângulo com normal para fora (formas convexas na origem)."""
    normal = normalize(cross(sub(b, a), sub(c, a)))
    centroid = ((a[0] + b[0] + c[0]) / 3.0,
                (a[1] + b[1] + c[1]) / 3.0,
                (a[2] + b[2] + c[2]) / 3.0)
    if dot(normal, centroid) < 0.0:
        b, c = c, b
        normal = (-normal[0], -normal[1], -normal[2])
    tris.append((a, b, c, normal))


def add_quad(tris, a, b, c, d):
    add_triangle(tris, a, b, c)
    add_triangle(tris, a, c, d)


def prism(chamfer_x=0.03, chamfer_y=0.025, half_x=0.18, half_y=0.15,
          half_z=0.05):
    """Prisma octogonal (chassi com cantos chanfrados), centrado na origem."""
    profile = [
        (half_x - chamfer_x, half_y),
        (half_x, half_y - chamfer_y),
        (half_x, -half_y + chamfer_y),
        (half_x - chamfer_x, -half_y),
        (-half_x + chamfer_x, -half_y),
        (-half_x, -half_y + chamfer_y),
        (-half_x, half_y - chamfer_y),
        (-half_x + chamfer_x, half_y),
    ]
    bottom = [(x, y, -half_z) for x, y in profile]
    top = [(x, y, half_z) for x, y in profile]
    n = len(profile)
    tris = []
    for i in range(n):
        j = (i + 1) % n
        add_quad(tris, bottom[i], bottom[j], top[j], top[i])
    bottom_center = (0.0, 0.0, -half_z)
    top_center = (0.0, 0.0, half_z)
    for i in range(n):
        j = (i + 1) % n
        add_triangle(tris, top_center, top[i], top[j])
        add_triangle(tris, bottom_center, bottom[j], bottom[i])
    return tris


def cylinder(radius, length, axis='z', segments=32):
    axis = axis.lower()
    half = length / 2.0
    if axis == 'z':
        u, v, w = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
    elif axis == 'y':
        u, v, w = (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)
    elif axis == 'x':
        u, v, w = (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)
    else:
        raise ValueError(f'eixo invalido: {axis}')

    def ring(z):
        pts = []
        for i in range(segments):
            a = 2.0 * math.pi * i / segments
            pts.append((
                w[0] * z + radius * (u[0] * math.cos(a) + v[0] * math.sin(a)),
                w[1] * z + radius * (u[1] * math.cos(a) + v[1] * math.sin(a)),
                w[2] * z + radius * (u[2] * math.cos(a) + v[2] * math.sin(a)),
            ))
        return pts

    bottom = ring(-half)
    top = ring(half)
    tris = []
    for i in range(segments):
        j = (i + 1) % segments
        add_quad(tris, bottom[i], bottom[j], top[j], top[i])
    cb = (w[0] * -half, w[1] * -half, w[2] * -half)
    ct = (w[0] * half, w[1] * half, w[2] * half)
    for i in range(segments):
        j = (i + 1) % segments
        add_triangle(tris, ct, top[i], top[j])
        add_triangle(tris, cb, bottom[j], bottom[i])
    return tris


def sphere(radius, segments=32, rings=16):
    tris = []
    # Gera quads entre anéis de latitude; os pólos viram triângulos.
    def point(theta, phi):
        return (
            radius * math.cos(theta) * math.cos(phi),
            radius * math.cos(theta) * math.sin(phi),
            radius * math.sin(theta),
        )

    for i in range(rings):
        theta0 = -math.pi / 2.0 + math.pi * i / rings
        theta1 = -math.pi / 2.0 + math.pi * (i + 1) / rings
        for j in range(segments):
            phi0 = 2.0 * math.pi * j / segments
            phi1 = 2.0 * math.pi * (j + 1) / segments
            p00 = point(theta0, phi0)
            p01 = point(theta0, phi1)
            p10 = point(theta1, phi0)
            p11 = point(theta1, phi1)
            if i == 0:
                add_triangle(tris, p00, p11, p10)
            elif i == rings - 1:
                add_triangle(tris, p00, p01, p10)
            else:
                add_quad(tris, p00, p01, p11, p10)
    return tris


def dae(name, tris, color):
    positions = []
    normals = []
    for a, b, c, n in tris:
        for p in (a, b, c):
            positions.extend(p)
            normals.extend(n)
    count = len(tris) * 3
    pairs = ' '.join(f'{i} {i}' for i in range(count))
    r, g, b = color
    return f'''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <contributor>
      <authoring_tool>robotica_praticas mesh generator</authoring_tool>
    </contributor>
    <created>2026-12-01T00:00:00</created>
    <modified>2026-12-01T00:00:00</modified>
    <unit name="meter" meter="1"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_materials>
    <material id="mat-{name}" name="{name}">
      <instance_effect url="#effect-{name}"/>
    </material>
  </library_materials>
  <library_effects>
    <effect id="effect-{name}">
      <profile_COMMON>
        <technique sid="common">
          <phong>
            <ambient><color>{r:.4f} {g:.4f} {b:.4f} 1</color></ambient>
            <diffuse><color>{r:.4f} {g:.4f} {b:.4f} 1</color></diffuse>
            <specular><color>0.25 0.25 0.25 1</color></specular>
            <shininess><float>20</float></shininess>
          </phong>
        </technique>
      </profile_COMMON>
      <extra>
        <technique profile="FCOLLADA">
          <double_sided>1</double_sided>
        </technique>
      </extra>
    </effect>
  </library_effects>
  <library_geometries>
    <geometry id="geom-{name}" name="{name}">
      <mesh>
        <source id="positions-{name}">
          <float_array id="positions-{name}-array" count="{len(positions)}">
            {' '.join(f'{v:.6f}' for v in positions)}
          </float_array>
          <technique_common>
            <accessor source="#positions-{name}-array" count="{count}" stride="3">
              <param name="X" type="float"/>
              <param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <source id="normals-{name}">
          <float_array id="normals-{name}-array" count="{len(normals)}">
            {' '.join(f'{v:.6f}' for v in normals)}
          </float_array>
          <technique_common>
            <accessor source="#normals-{name}-array" count="{count}" stride="3">
              <param name="X" type="float"/>
              <param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="vertices-{name}">
          <input semantic="POSITION" source="#positions-{name}"/>
        </vertices>
        <triangles material="mat-{name}" count="{len(tris)}">
          <input semantic="VERTEX" source="#vertices-{name}" offset="0"/>
          <input semantic="NORMAL" source="#normals-{name}" offset="1"/>
          <p>{pairs}</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="node-{name}" name="{name}">
        <instance_geometry url="#geom-{name}">
          <bind_material>
            <technique_common>
              <instance_material symbol="mat-{name}" target="#mat-{name}"/>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene>
    <instance_visual_scene url="#Scene"/>
  </scene>
</COLLADA>
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--out',
        default='ros2_ws/src/model_description/models/model_description/meshes')
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    meshes = {
        'chassis': (prism(), (0.22, 0.24, 0.28)),
        'wheel': (cylinder(0.06, 0.035, axis='y', segments=40),
                  (0.05, 0.05, 0.05)),
        'caster': (sphere(0.025, segments=24, rings=12),
                   (0.05, 0.05, 0.05)),
        'lidar': (cylinder(0.045, 0.05, axis='z', segments=32),
                  (0.85, 0.10, 0.10)),
        'camera': (prism(chamfer_x=0.004, chamfer_y=0.004,
                         half_x=0.015, half_y=0.035, half_z=0.025),
                   (0.10, 0.25, 0.90)),
        'imu': (prism(chamfer_x=0.004, chamfer_y=0.004,
                      half_x=0.02, half_y=0.02, half_z=0.006),
                (0.10, 0.75, 0.20)),
        'gps': (cylinder(0.025, 0.02, axis='z', segments=28),
                (0.95, 0.55, 0.05)),
    }

    for name, (tris, color) in meshes.items():
        path = out / f'{name}.dae'
        path.write_text(dae(name, tris, color), encoding='utf-8')
        print(f'{path}  ({len(tris)} triangulos)')


if __name__ == '__main__':
    main()
