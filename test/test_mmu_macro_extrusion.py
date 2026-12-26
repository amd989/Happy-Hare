# Happy Hare tests: moves emitted by the shipped macros.
#
# Klipper splits a G1 line on every letter, so a number rendered in exponent notation is cut
# at its 'e': "G1 E5.9e-05" is read as E5.9 followed by E-05, the last one wins, and the
# extruder retracts 5mm. "G1 X5.6e-17" even moves the extruder although it has no E word at
# all. Python renders any float below 1e-4 that way, so a macro must never put a bare computed
# float into a G1 line.
#
# These tests run the real macro bodies and read the G1 lines back as Klipper would.

import logging
import math
import re
import unittest
from collections import namedtuple

from test.hh import profiles, session

logging.getLogger().setLevel(logging.CRITICAL)

PROFILE = profiles.get('boxturtle').derive('boxturtle_macro_extrusion', syms={
    'MMU_HAS_BLOBIFIER': True,
    'PIN_BLOBIFIER_SERVO': 'unit0:PA1',
    'CHOICE_PURGE_MACRO_PURGE': True,
    'MMU_HAS_TOOLHEAD_CUTTER': True,
})

# What is left when lengths that should cancel out do not quite: 6.661338147750939e-16
RESIDUAL = 20.0 - 19.2 - 0.8

# From klippy/gcode.py. The harness has its own, more forgiving, line parser
KLIPPER_ARGS_R = re.compile('([A-Z_]+|[A-Z*])')

Coord = namedtuple('Coord', 'x y z e')


def klipper_params(line):
    parts = KLIPPER_ARGS_R.split(line.upper())
    return {parts[i]: parts[i + 1].strip() for i in range(1, len(parts), 2)}


class TestMacroExtrusion(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.hh = session(PROFILE)
        cls.addClassCleanup(cls.hh.close)
        cls.hh.boot()
        # Klipper reports the raw config here, the harness leaves it empty
        cls.hh.printer.lookup_object('configfile').status_raw_config = {
            'extruder': {'filament_diameter': '1.75'}}
        for name in ('_MMU_PURGE', '__MMU_PURGE_SEGMENT', '_MMU_RETRACT', '_MMU_UNRETRACT',
                     '_MMU_CUT_TIP', '__BLOBIFIER_EXTRUDER_MOVE', '_MMU_PARK',
                     '_MMU_RESTORE_POSITION', '_CUT_TIP_MOVE_TO_CUTTER_PIN',
                     '_CUT_TIP_DO_CUT_MOTION',
                     'BLOBIFIER_CLEAN'):
            cls.hh.printer.harness_macro_effects[name] = lambda macro, gcmd: macro.run_body(gcmd)

    def setUp(self):
        self.set_variables('_MMU_PARK', retracted_length=0)
        self.hh.mmu.toolchange_purge_volume = 0.

    def set_variables(self, macro, **variables):
        macro = self.hh.printer.lookup_object('gcode_macro %s' % macro)
        self.addCleanup(setattr, macro, 'variables', macro.variables)
        macro.variables = dict(macro.variables, **variables)

    def moves(self, command):
        """Run a macro and return the params Klipper would see for each G1 it emits."""
        at = len(self.hh.gcode.executed)
        self.hh.run_gcode(command)
        self.assertEqual(self.hh.errors, [])
        lines = [line for line in self.hh.gcode.executed[at:] if line.startswith('G1 ')]
        self.assertTrue(lines, "%s did not move" % command)
        return [klipper_params(line) for line in lines]

    def extrusions(self, command):
        return [float(move['E']) for move in self.moves(command) if 'E' in move]

    def purge(self, length):
        # Happy Hare works out the volume with math.pi, the macro divides by 3.1415
        self.hh.mmu.toolchange_purge_volume = length * math.pi * (1.75 / 2) ** 2
        return self.extrusions('_MMU_PURGE')

    def test_purge_extrudes_the_requested_length(self):
        for length in (0.5, 2.0, 3.0, 4.0, 20.0, 61.7):
            with self.subTest(length=length):
                moves = self.purge(length)
                self.assertGreaterEqual(min(moves), 0.)
                self.assertAlmostEqual(sum(moves), length * math.pi / 3.1415, places=4)

    def test_purge_undoes_and_restores_a_tiny_retraction(self):
        self.set_variables('_MMU_PARK', retracted_length=RESIDUAL)
        moves = self.purge(2.0)
        self.assertAlmostEqual(moves[0], 0.)
        self.assertAlmostEqual(moves[-1], 0.)
        self.assertAlmostEqual(sum(moves), 2.0, places=3)

    def test_retract_and_unretract_a_tiny_length(self):
        for command in ('_MMU_RETRACT LENGTH=%s' % RESIDUAL, '_MMU_UNRETRACT'):
            with self.subTest(command=command):
                self.set_variables(
                    '_MMU_PARK', retracted_length=RESIDUAL if 'UN' in command else 0)
                for move in self.extrusions(command):
                    self.assertAlmostEqual(move, 0.)

    def test_cut_tip_when_the_fragment_cancels_out_the_retract(self):
        unit = self.hh.mmu.mmu_unit()
        unit.toolhead_wrapper.p.toolhead_residual_filament = 0.
        self.addCleanup(setattr, unit.extruder_wrapper, 'filament_cut_fragment', unit.extruder_wrapper.filament_cut_fragment)
        unit.extruder_wrapper.filament_cut_fragment = 19.2
        self.set_variables('_MMU_PARK', retracted_length=0.8)
        self.set_position(100., 100., 5.)
        self.set_variables('_MMU_CUT_TIP_VARS', retract_length=20., pushback_length=15.,
                           rip_length=0.)
        for move in self.extrusions('_MMU_CUT_TIP'):
            self.assertAlmostEqual(move, 0.)

    def test_blobifier_move_with_tiny_values(self):
        move, = self.moves('__BLOBIFIER_EXTRUDER_MOVE E=0.04 NEW_Z=4.5e-05 EXTRUDER_SPEED=300')
        self.assertAlmostEqual(float(move['Z']), 4.5e-05, places=5)
        self.assertAlmostEqual(float(move['E']), 0.04)

        move, = self.moves('__BLOBIFIER_EXTRUDER_MOVE E=0.04 NEW_Z=0.01 EXTRUDER_SPEED=6e-05')
        self.assertAlmostEqual(float(move['E']), 0.04)
        self.assertGreater(float(move['F']), 0.)

        for sign in ('', '-'):
            move, = self.moves(
                '__BLOBIFIER_EXTRUDER_MOVE E=%s%s EXTRUDER_SPEED=300' % (sign, RESIDUAL))
            self.assertAlmostEqual(float(move['E']), 0.)

    def test_ordinary_lengths_are_unchanged(self):
        self.assertEqual(self.extrusions('_MMU_RETRACT LENGTH=1.25'), [-1.25])
        self.assertEqual(self.extrusions('_MMU_UNRETRACT'), [1.25])
        self.assertEqual(self.extrusions('__MMU_PURGE_SEGMENT LENGTH=2.0'), [2.0])

    # -- Travel moves: a coordinate next to zero must not turn into an extruder move --------

    def set_status(self, name, **values):
        obj = self.hh.printer.lookup_object(name)
        original = obj.get_status
        self.addCleanup(setattr, obj, 'get_status', original)
        obj.get_status = lambda eventtime=None: dict(original(eventtime), **values)

    def set_position(self, x, y, z):
        # Klipper reports named coordinates, the harness plain tuples
        self.set_status('gcode_move', gcode_position=Coord(x, y, z, 0.),
                        position=Coord(x, y, z, 0.))
        self.set_status('toolhead', axis_minimum=Coord(0., 0., 0., 0.),
                        axis_maximum=Coord(200., 200., 200., 0.),
                        position=Coord(x, y, z, 0.))

    def assert_travel(self, command, *expected):
        moves = self.moves(command)
        for move in moves:
            self.assertNotIn('E', move, command)
        self.assertEqual(len(moves), len(expected), moves)
        for move, coords in zip(moves, expected):
            self.assertEqual(set(move) & set('XYZ'), set(coords))
            for axis, value in coords.items():
                self.assertAlmostEqual(float(move[axis]), value, places=4)

    def test_park_from_next_to_the_origin(self):
        self.set_position(RESIDUAL, RESIDUAL, 5.)
        self.set_variables('_MMU_PARK', toolchange_z=-1)
        self.set_status('mmu', print_state='printing')
        self.assert_travel(
            '_MMU_PARK FORCE_PARK=1 X=%s Y=%s Z_HOP=1 RAMP=5' % (RESIDUAL, RESIDUAL),
            {'X': 5 / math.sqrt(2), 'Y': 5 / math.sqrt(2), 'Z': 6.},
            {'X': 0., 'Y': 0., 'Z': 6.},
            {'X': 0., 'Y': 0.})
        self.set_variables('_MMU_PARK', toolchange_z=-1)
        self.assert_travel('_MMU_PARK FORCE_PARK=1 X=%s' % RESIDUAL, {'Z': 5.}, {'X': 0.})
        self.assert_travel('_MMU_PARK FORCE_PARK=1 Y=%s' % RESIDUAL, {'Z': 5.}, {'Y': 0.})

    def test_coordinates_keep_their_exact_value(self):
        # Klipper rejects a move that is past the axis limit by any amount, so a park that
        # stops at the limit must not be rounded up
        offset = 0.1234567
        self.set_position(100., 100., 199.)
        self.set_status('gcode_move', position=Coord(100., 100., 199. + offset, 0.))
        self.set_variables('_MMU_PARK', toolchange_z=-1)
        lift, park = self.moves('_MMU_PARK FORCE_PARK=1 X=0.1 Y=%s Z_HOP=5' % (100 / 3))
        self.assertEqual(float(lift['Z']), 200. - (199. + offset - 199.))
        self.assertEqual((float(park['X']), float(park['Y'])), (0.1, 100 / 3))

        move, = self.moves('_SAFE_G1 X=%s' % RESIDUAL)
        self.assertEqual(float(move['X']), RESIDUAL)

    def test_restore_to_next_to_the_origin(self):
        near_origin = '%s, %s, %s' % (RESIDUAL, RESIDUAL, RESIDUAL)
        self.set_variables('_MMU_PARK', saved_pos=True, saved_xyz=near_origin.split(','),
                           toolchange_z=RESIDUAL, park_operation='toolchange')
        restore = {'Z': 0.}, {'X': 0., 'Y': 0.}, {'X': 0., 'Y': 0., 'Z': 0.}
        self.assert_travel('_MMU_RESTORE_POSITION', *restore)

        self.set_variables('_MMU_PARK', next_pos=True, next_xy=[RESIDUAL, RESIDUAL])
        self.set_variables('_MMU_SEQUENCE_VARS', restore_xy_pos='next')
        self.assert_travel('_MMU_RESTORE_POSITION', *restore)

    def test_cut_tip_travel_next_to_the_origin(self):
        self.set_position(RESIDUAL, RESIDUAL, 5.)
        self.set_variables('_MMU_CUT_TIP_VARS', cutting_axis='x', safe_margin_xy=[30., 30.],
                           pin_loc_compressed_xy=[RESIDUAL, RESIDUAL], rip_length=0.,
                           gantry_servo_enabled=False, cut_iterations=1)
        pin = 'PIN_PARK_X_LOC=%s PIN_PARK_Y_LOC=%s' % (RESIDUAL, RESIDUAL)
        origin = {'X': 0., 'Y': 0.}
        self.assert_travel('_CUT_TIP_MOVE_TO_CUTTER_PIN ' + pin, origin, origin, origin)
        self.assert_travel('_CUT_TIP_DO_CUT_MOTION ' + pin, origin, origin, origin, {'X': 30.})

        self.set_position(100., RESIDUAL, 5.)
        self.assert_travel(
            '_CUT_TIP_MOVE_TO_CUTTER_PIN ' + pin, {'X': 30., 'Y': 0.}, origin)

    def test_blobifier_brush_next_to_the_origin(self):
        self.set_position(100., 100., 0.)
        self.set_variables('BLOBIFIER', initialized=1)
        self.set_variables('_BLOBIFIER_SAFE_DESCEND', brush=True)
        self.set_variables('_BLOBIFIER_VARS', skew_correction=0., brush_y_offset=200. - 1e-13,
                           brush_top=1., clearance_z=5., brush_start=40., brush_width=30.,
                           wipe_qty=1)
        self.assert_travel('BLOBIFIER_CLEAN', {'Z': 6.}, {'X': 40.}, {'Y': 0.}, {'Z': 6.},
                           {'Z': 1.}, {'X': 70.}, {'X': 40.}, {'X': 30.})


if __name__ == '__main__':
    unittest.main()
