# Happy Hare tests: extruder moves emitted by the shipped macros.
#
# Klipper splits a G1 line on every letter, so a number rendered in exponent notation is cut
# at its 'e': "G1 E5.9e-05" is read as E5.9 followed by E-05, the last one wins, and the
# extruder retracts 5mm. Python renders any float below 1e-4 that way, so a macro must never
# put a bare computed float into a G1 line.
#
# These tests run the real macro bodies and read the G1 lines back as Klipper would.

import logging
import math
import re
import unittest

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
                     '_MMU_CUT_TIP', '__BLOBIFIER_EXTRUDER_MOVE'):
            cls.hh.printer.harness_macro_effects[name] = lambda macro, gcmd: macro.run_body(gcmd)

    def setUp(self):
        self.set_variables('_MMU_PARK', retracted_length=0)
        self.hh.mmu.toolchange_purge_volume = 0.

    def set_variables(self, macro, **variables):
        macro = self.hh.printer.lookup_object('gcode_macro %s' % macro)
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
        unit.extruder_wrapper.filament_remaining = 19.2
        self.set_variables('_MMU_PARK', retracted_length=0.8)
        self.set_variables('_MMU_CUT_TIP_VARS', retract_length=20., pushback_length=15.)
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


if __name__ == '__main__':
    unittest.main()
