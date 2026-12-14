"""STL binarios en milímetros. Python 3, sin dependencias externas."""

from collections import Counter
from itertools import pairwise, product
from pathlib import Path
from struct import pack


def block(x0, x1, y0, y1, z0, z1):
    return ((x0, x1), (y0, y1), (z0, z1))


def hole(x, y, side=4.5):
    half = side / 2
    return block(x - half, x + half, y - half, y + half, -1, 200)


def mesh(solids, cuts, print_orientation=lambda p: p):
    planes = [
        sorted({coordinate for shape in solids + cuts for coordinate in shape[axis]})
        for axis in range(3)
    ]
    spans = [list(pairwise(axis)) for axis in planes]

    def contains(shape, point):
        return all(low < value < high for (low, high), value in zip(shape, point))

    filled = set()
    for cell in product(*(range(len(axis)) for axis in spans)):
        center = [sum(spans[axis][index]) / 2 for axis, index in enumerate(cell)]
        if any(contains(s, center) for s in solids) and not any(contains(s, center) for s in cuts):
            filled.add(cell)

    faces = []
    for cell in sorted(filled):
        for axis, sign in product(range(3), (-1, 1)):
            neighbor = list(cell)
            neighbor[axis] += sign
            if tuple(neighbor) in filled:
                continue
            u, v = (axis + 1) % 3, (axis + 2) % 3
            corners = []
            for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                point = [0.0] * 3
                point[axis] = spans[axis][cell[axis]][int(sign > 0)]
                point[u] = spans[u][cell[u]][a]
                point[v] = spans[v][cell[v]][b]
                corners.append(tuple(print_orientation(point)))
            if sign < 0:
                corners.reverse()
            a, b, c, d = corners
            faces.extend(((a, b, c), (a, c, d)))
    return faces


def normal(face):
    a, b, c = face
    u, v = [b[i] - a[i] for i in range(3)], [c[i] - a[i] for i in range(3)]
    cross = [u[(i+1)%3] * v[(i+2)%3] - u[(i+2)%3] * v[(i+1)%3] for i in range(3)]
    length = sum(value * value for value in cross) ** 0.5
    return [value / length for value in cross]


def export(name, solids, cuts, orientation=lambda p: p):
    triangles = mesh(solids, cuts, orientation)
    edges = Counter(tuple(sorted((start, end))) for a, b, c in triangles
                    for start, end in ((a, b), (b, c), (c, a)))
    assert triangles and all(count == 2 for count in edges.values()), name
    vertices = {vertex for face in triangles for vertex in face}
    bounds = [(min(v[i] for v in vertices), max(v[i] for v in vertices)) for i in range(3)]
    assert bounds[2][0] == 0, name
    destination = Path(__file__).resolve().parent / "STL"
    destination.mkdir(exist_ok=True)
    with (destination / (name + ".stl")).open("wb") as stl:
        stl.write(name.encode("ascii").ljust(80, b" "))
        stl.write(pack("<I", len(triangles)))
        for face in triangles:
            stl.write(pack("<12fH", *normal(face), *face[0], *face[1], *face[2], 0))
    print(name, len(triangles), [high - low for low, high in bounds])


def main():
    export("01_base", [block(0, 160, 0, 180, 0, 7)],
           [hole(x, y) for x, y in product((50, 80), (60, 80))])

    # El mástil sale apoyado sobre un costado. Su altura montada es 105 mm.
    export("02_mastil_imprimir_2", [block(0, 42, 0, 12, 0, 8),
                                  block(12, 30, 0, 12, 0, 105),
                                  block(0, 42, 0, 12, 97, 105)],
           [hole(x, 6) for x in (6, 36)], lambda p: (p[0], 105-p[2], p[1]))

    export("03_brazo", [block(0, 195, 0, 32, 0, 18)],
           [hole(x, y) for x, y in product((5, 35), (6, 26))]
           + [hole(x + delta, 16) for x, delta in product((95, 135, 175), (-13, 13))])

    # Los dos M4 fijan la placa al brazo. Las ranuras alojan las bridas del servo.
    slots = [block(x, x + 4, y, y + 6, -1, 7)
             for x, y in product((5, 33), (35, 54))]
    export("04_soporte_directo_servo", [block(0, 42, 0, 68, 0, 7)],
           [hole(x, 16) for x in (8, 34)] + slots)

    export("05_apoyo_imprimir_2", [block(0, 10, 0, 170, 0, 12)], [])


if __name__ == "__main__":
    main()
