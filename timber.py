import math

import cadquery as cq

class TimberHouse:
    WIDTH = 60
    LENGTH = 90

    WALL_HEIGHT = 48
    WALL_THICKNESS = 3

    CUT_MARGIN = 0.001

    BEAM_WIDTH = 3
    BEAM_THICKNESS = 1.8

    PANEL_THICKNESS = 1.2

    MUNTIN_WIDTH = 1.2

    POCKET_DEPTH = 1

    COLLAR_HEIGHT = 16

    MIDDLE_RAIL_HEIGHT = 24

    SIDE_BAY_COUNT = 5
    GABLE_BAY_COUNT = 3

    ROOF_ANGLE = 50
    ROOF_THICKNESS = 2.4
    ROOF_EAVE_OVERHANG = 6
    ROOF_GABLE_OVERHANG = 5

    RIDGE_KEY_DEPTH = 8

    FIT_CLEARANCE = 0.1
    ROOF_CLEARANCE = 0.2

    def __init__(self):
        assert self.POCKET_DEPTH < self.WALL_THICKNESS, 'Pockets go through the walls'

        self.half_width = self.WIDTH/2
        self.half_length = self.LENGTH/2

        self.slope = math.tan(math.radians(self.ROOF_ANGLE))
        self.ridge_z = self.WALL_HEIGHT + self.half_width*self.slope

        self.relief = self.BEAM_THICKNESS - self.POCKET_DEPTH

        self.gable_half_span = self.half_width + self.relief
        self.side_half_span = self.half_length - self.POCKET_DEPTH - self.FIT_CLEARANCE

        self.top_rail_z = self.WALL_HEIGHT - self.BEAM_WIDTH
        self.collar_z = self.WALL_HEIGHT + self.COLLAR_HEIGHT

        self.storeys = [
            (self.BEAM_WIDTH, self.MIDDLE_RAIL_HEIGHT),
            (self.MIDDLE_RAIL_HEIGHT + self.BEAM_WIDTH, self.top_rail_z)
        ]

        self.side_windows = [(1, 1), (3, 1)]
        self.front_windows = [(1, 1)]
        self.back_windows = [(1, 0), (1, 1)]

    def fuse(self, shapes):
        first, *others = [shape.val() for shape in shapes]

        return cq.Workplane(obj=first.fuse(*others).clean())

    def slab(self, y0, y1, z0, z1, thickness):
        return cq.Workplane('XY').box(thickness, y1 - y0, z1 - z0, centered=False).translate((0, y0, z0))

    def beam(self, start, end, width, thickness):
        length = math.dist(start, end)
        angle = math.degrees(math.atan2(end[1] - start[1], end[0] - start[0]))

        return (
            self.slab(0, length, -width/2, width/2, thickness)
            .rotate((0, 0, 0), (1, 0, 0), angle)
            .translate((0, *start))
        )

    def under_roof(self, clearance):
        reach = self.half_width*2
        apex_z = self.ridge_z - clearance/math.cos(math.radians(self.ROOF_ANGLE))

        return (
            cq.Workplane('YZ')
            .polyline([
                (-reach, -self.CUT_MARGIN*2),
                (reach, -self.CUT_MARGIN*2),
                (reach, apex_z - reach*self.slope),
                (0, apex_z),
                (-reach, apex_z - reach*self.slope)
            ])
            .close()
            .extrude(self.LENGTH, both=True)
        )

    def bay(self, half_span, count, index):
        pitch = (half_span*2 - self.BEAM_WIDTH)/count
        start = -half_span + self.BEAM_WIDTH + index*pitch

        return start, start + pitch - self.BEAM_WIDTH

    def brace(self, bay, storey, rising, clearance, thickness):
        (y0, y1), (z0, z1) = bay, storey

        start, end = ((y0, z0), (y1, z1)) if rising else ((y0, z1), (y1, z0))

        overlap = self.BEAM_WIDTH/2

        return (
            self.beam(start, end, self.BEAM_WIDTH + clearance*2, thickness)
            .intersect(self.slab(y0 - overlap, y1 + overlap, z0 - overlap, z1 + overlap, thickness))
        )

    def lattice(self, half_span, count, clearance, thickness):
        c = clearance

        rails = [0, self.MIDDLE_RAIL_HEIGHT, self.top_rail_z]

        beams = [self.slab(-half_span - c, -half_span + self.BEAM_WIDTH + c, 0, self.WALL_HEIGHT, thickness)]

        for index in range(count):
            y = self.bay(half_span, count, index)[1]
            beams.append(self.slab(y - c, y + self.BEAM_WIDTH + c, 0, self.WALL_HEIGHT, thickness))

        for z in rails:
            beams.append(self.slab(-half_span - c, half_span + c, max(z - c, 0), z + self.BEAM_WIDTH + c, thickness))

        for level, storey in enumerate(self.storeys):
            for index in (0, count - 1):
                rising = (index == 0) == (level == 0)
                beams.append(self.brace(self.bay(half_span, count, index), storey, rising, c, thickness))

        return self.fuse(beams)

    def truss(self, clearance, thickness):
        width = self.BEAM_WIDTH + clearance*2
        inset = self.BEAM_WIDTH/2/math.cos(math.radians(self.ROOF_ANGLE))

        apex = (0, self.ridge_z - inset)
        reach = self.half_width + self.BEAM_WIDTH

        collar_z = self.collar_z + self.BEAM_WIDTH/2
        collar_reach = (apex[1] - collar_z)/self.slope

        beams = [
            self.beam((0, self.WALL_HEIGHT - self.BEAM_WIDTH/2), apex, width, thickness),
            self.beam((-collar_reach, collar_z), (collar_reach, collar_z), width, thickness)
        ]

        for side in (-1, 1):
            foot = (side*reach, apex[1] - reach*self.slope)
            beams.append(self.beam(foot, apex, width, thickness))

        span = self.gable_half_span + clearance

        return self.fuse(beams).intersect(self.slab(-span, span, self.WALL_HEIGHT - self.BEAM_WIDTH, self.ridge_z, thickness))

    def gable_lattice(self, clearance, thickness):
        return (
            self.lattice(self.gable_half_span, self.GABLE_BAY_COUNT, clearance, thickness)
            .union(self.truss(clearance, thickness))
        )

    def side_lattice(self, clearance, thickness):
        return self.lattice(self.side_half_span, self.SIDE_BAY_COUNT, clearance, thickness)

    def muntins(self, half_span, count, windows):
        muntins = []

        for index, level in windows:
            y0, y1 = self.bay(half_span, count, index)
            z0, z1 = self.storeys[level]
            y, z = (y0 + y1)/2, (z0 + z1)/2

            muntins += [
                self.beam((y, z0 - 1), (y, z1 + 1), self.MUNTIN_WIDTH, self.PANEL_THICKNESS),
                self.beam((y0 - 1, z), (y1 + 1, z), self.MUNTIN_WIDTH, self.PANEL_THICKNESS)
            ]

        return muntins

    def openings(self, half_span, count, windows):
        return [
            self.slab(*self.bay(half_span, count, index), *self.storeys[level], self.WALL_THICKNESS*2)
            .translate((-self.WALL_THICKNESS*1.5, 0, 0))
            for index, level in windows
        ]

    def door(self, clearance, thickness):
        y0, y1 = self.bay(self.gable_half_span, self.GABLE_BAY_COUNT, 1)
        z0, z1 = self.storeys[0]

        return self.slab(y0 - clearance, y1 + clearance, z0 - clearance, z1 + clearance, thickness)

    def place(self, shape, distance, angle):
        return shape.translate((distance - self.POCKET_DEPTH, 0, 0)).rotate((0, 0, 0), (0, 0, 1), angle)

    def frame(self, lattice, panels, distance, angle):
        return self.place(self.fuse([lattice, *panels]), distance, angle).intersect(self.under_roof(self.ROOF_CLEARANCE))

    def gable_frame(self, windows, angle, panels=()):
        return self.frame(
            self.gable_lattice(0, self.BEAM_THICKNESS),
            [*self.muntins(self.gable_half_span, self.GABLE_BAY_COUNT, windows), *panels],
            self.half_length,
            angle
        )

    def front_frame(self):
        return self.gable_frame(self.front_windows, 0, [self.door(0, self.PANEL_THICKNESS)])

    def back_frame(self):
        return self.gable_frame(self.back_windows, 180)

    def side_frame(self, angle):
        return self.frame(
            self.side_lattice(0, self.BEAM_THICKNESS),
            self.muntins(self.side_half_span, self.SIDE_BAY_COUNT, self.side_windows),
            self.half_width,
            angle
        )

    def side_frames(self):
        return [self.side_frame(90), self.side_frame(270)]

    def body(self):
        cavity = cq.Workplane('XY').box(
            self.LENGTH - self.WALL_THICKNESS*2,
            self.WIDTH - self.WALL_THICKNESS*2,
            self.ridge_z*3
        )

        shell = (
            cq.Workplane('XY')
            .box(self.LENGTH, self.WIDTH, self.ridge_z, centered=(True, True, False))
            .intersect(self.under_roof(0))
            .cut(cavity)
        )

        gable_pocket = self.gable_lattice(self.FIT_CLEARANCE, self.WALL_THICKNESS)
        side_pocket = self.side_lattice(self.FIT_CLEARANCE, self.WALL_THICKNESS)

        gable = (self.gable_half_span, self.GABLE_BAY_COUNT)
        side = (self.side_half_span, self.SIDE_BAY_COUNT)

        front_cuts = [gable_pocket, self.door(self.FIT_CLEARANCE, self.WALL_THICKNESS), *self.openings(*gable, self.front_windows)]
        back_cuts = [gable_pocket, *self.openings(*gable, self.back_windows)]
        side_cuts = [side_pocket, *self.openings(*side, self.side_windows)]

        cuts = [
            self.place(cut, distance, angle).val()
            for cuts, distance, angle in (
                (front_cuts, self.half_length, 0),
                (back_cuts, self.half_length, 180),
                (side_cuts, self.half_width, 90),
                (side_cuts, self.half_width, 270)
            )
            for cut in cuts
        ]

        return cq.Workplane(obj=shell.val().cut(*cuts).clean())

    def roof(self):
        reach = self.half_width + self.ROOF_EAVE_OVERHANG
        eave_z = self.ridge_z - reach*self.slope
        rise = self.ROOF_THICKNESS/math.cos(math.radians(self.ROOF_ANGLE))

        shell = (
            cq.Workplane('YZ')
            .polyline([
                (-reach, eave_z),
                (0, self.ridge_z),
                (reach, eave_z),
                (reach, eave_z + rise),
                (0, self.ridge_z + rise),
                (-reach, eave_z + rise)
            ])
            .close()
            .extrude(self.half_length + self.ROOF_GABLE_OVERHANG, both=True)
        )

        key_z = self.ridge_z - self.RIDGE_KEY_DEPTH
        key_reach = self.RIDGE_KEY_DEPTH/self.slope

        key = (
            cq.Workplane('YZ')
            .polyline([(-key_reach, key_z), (key_reach, key_z), (0, self.ridge_z)])
            .close()
            .extrude(self.half_length - self.WALL_THICKNESS - self.ROOF_CLEARANCE, both=True)
        )

        return shell.union(key)

ROOF = 'hsl(10, 45%, 40%)'
PLASTER = 'hsl(40, 30%, 92%)'
DARK_WOOD = 'hsl(30, 40%, 22%)'

house = TimberHouse()

show_object(house.body(), PLASTER)
show_object(house.front_frame(), DARK_WOOD)
show_object(house.back_frame(), DARK_WOOD)
show_object(house.side_frames(), DARK_WOOD)
show_object(house.roof(), ROOF)
