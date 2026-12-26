# Happy Hare test harness - RESUME with nothing loaded in the extruder.
#
# A print that was using filament when it paused must not resume without any. The case that
# test_mmu_confirm_loaded.py doesn't cover is a deliberate filament change: nothing failed, the
# filament was simply unloaded during the pause and RESUME pressed too early. It must be refused
# before the wrapped RESUME runs because that is what restarts the file.
#
# Resuming unloaded is legitimate when the print paused with nothing loaded (before the first
# tool) or because an unload failed, e.g. in the end gcode.
#
#   ./venv/bin/python -m unittest test.test_mmu_resume_unloaded
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
import unittest
from unittest.mock import patch

from test.hh import profiles
from test.test_mmu_confirm_loaded import (
    ConfirmLoadedTestCase, FILAMENT_POS_LOADED, FILAMENT_POS_UNLOADED, TIP_AT_GATE
)

logging.getLogger().setLevel(logging.CRITICAL)

PRUSA_MMU3_IR = profiles.PRUSA_MMU3.derive(
    'prusa_mmu3_ir',
    syms={'MMU_HAS_SENSOR_EXTRUDER': True, 'PIN_EXTRUDER_SENSOR': 'mcu:PA7'},
    description='Prusa MMU3 with an extruder entry (IR) sensor')


class ResumeTestCase(ConfirmLoadedTestCase):
    PROFILE = PRUSA_MMU3_IR

    def setUp(self):
        super().setUp()
        # Spy on everything run through the wrapper: '__RESUME' is what restarts the file
        self.wrapped = []
        wrap_gcode_command = self.mmu.wrap_gcode_command
        def spy(command, *args, **kwargs):
            self.wrapped.append(command)
            return wrap_gcode_command(command, *args, **kwargs)
        self.mmu.wrap_gcode_command = spy

    def restarted(self):
        return any(c.startswith('__RESUME') for c in self.wrapped)

    def resume(self):
        self.clear_errors()
        del self.wrapped[:]
        self.gcode('RESUME')

    def assertRefused(self, reason='no filament is loaded'):
        self.resume()
        self.assertEqual(len(self.mmu_issues()), 1, self.hh.errors)
        self.assertIn('Cannot resume', self.mmu_issues()[0])
        self.assertIn(reason, self.mmu_issues()[0])
        self.assertFalse(self.restarted(), 'the file was restarted before the check')
        self.assertTrue(self.mmu.is_mmu_paused())
        self.assertTrue(self.mmu.is_printer_paused())

    def assertResumes(self):
        self.resume()
        self.assertEqual(self.mmu_issues(), [])
        self.assertTrue(self.restarted())
        self.assertTrue(self.mmu.is_printing())
        self.assertFalse(self.mmu.is_printer_paused())

    def unload(self):
        self.gcode('MMU_UNLOAD')
        self.assertEqual(self.mmu.filament_pos, FILAMENT_POS_UNLOADED)


class TestUnloadedDuringThePause(ResumeTestCase):

    def test_filament_change_resumed_too_early(self):
        """The steps of a filament change macro: refused until the new filament is loaded."""
        self.start_print(0)
        self.pause()
        self.unload()
        self.gcode('MMU_EJECT')
        self.assertRefused('MMU_CHANGE_TOOL TOOL=0')
        self.assertRefused()                                # and it stays refused

        self.hh.place_filament(0, position=TIP_AT_GATE)
        self.gcode('MMU_PRELOAD GATE=0')
        self.gcode('MMU_LOAD')
        self.assertEqual(self.mmu.filament_pos, FILAMENT_POS_LOADED)
        self.assertResumes()

    def test_ordinary_pause(self):
        """PAUSE doesn't pause the MMU, so this takes a different path to the same refusal."""
        self.start_print(0)
        self.gcode('PAUSE')
        self.assertFalse(self.mmu.is_mmu_paused())
        self.unload()
        self.assertRefused()
        self.gcode('MMU_CHANGE_TOOL TOOL=0')
        self.assertResumes()

    def test_mmu_error_after_an_ordinary_pause_and_unload(self):
        self.start_print(0)
        self.gcode('PAUSE')
        self.unload()
        self.pause()                                        # second pause sees nothing loaded
        self.assertRefused()

    def test_refusal_does_not_unlock(self):
        """Unlocking heats and goes back to the short idle timeout, which would lose the position."""
        self.start_print(0)
        self.pause()
        self.unload()
        unlocked = []
        self.mmu._mmu_unlock = lambda: unlocked.append(True)
        self.assertRefused()
        self.assertEqual(unlocked, [])
        self.assertTrue(self.mmu.is_mmu_paused_and_locked())

    def test_refusal_shows_why_in_a_dialog(self):
        self.start_print(0)
        self.pause()
        self.unload()
        shown = []
        show_error = self.mmu.error_dialog.show_error
        def spy(msg, reason, hint=None, **kwargs):
            shown.append((msg, reason, hint))
            return show_error(msg, reason, hint, **kwargs)
        self.mmu.error_dialog.show_error = spy
        self.assertRefused()
        self.assertEqual(len(shown), 1)
        msg, reason, hint = shown[0]
        self.assertEqual(msg, 'Print is still paused')
        self.assertIn('no filament is loaded', reason)
        self.assertEqual(hint, 'Run MMU_CHANGE_TOOL TOOL=0, then RESUME')
        self.assertTrue(self.mmu.error_dialog.active)

    def test_position_forced_to_unloaded_after_a_runout(self):
        self.gcode('MMU_ENDLESS_SPOOL ENABLE=0')
        self.start_print(0)
        self.gcode('MMU_TEST_RUNOUT')
        self.assertTrue(self.mmu.is_mmu_paused())
        self.gcode('MMU_RECOVER LOADED=0')
        self.assertRefused()


class TestUnloadedDuringThePauseSharedExitOnly(TestUnloadedDuringThePause):
    PROFILE = 'prusa_mmu3'


class TestUnloadedDuringThePauseBoxTurtle(TestUnloadedDuringThePause):
    PROFILE = 'boxturtle'


class TestRefusedBeforeTheFileRestarts(ResumeTestCase):

    def test_failed_toolchange_asks_for_the_new_tool(self):
        self.start_print(0)
        self.gcode('MMU_CHANGE_TOOL TOOL=3')                # gate 3 never preloaded
        self.assertTrue(self.mmu.is_mmu_paused())
        self.assertRefused('MMU_CHANGE_TOOL TOOL=3')

    def test_loaded_but_a_sensor_is_empty(self):
        self.start_print(0)
        self.pause()
        self.hh.sensor('extruder').set(False)
        self.assertRefused('Loaded check failed')


class TestResumingUnloadedIsLegitimate(ResumeTestCase):

    def test_loaded_and_unloaded_again_before_the_first_tool(self):
        """MMU_LOAD in a pause leaves _next_tool set. That is not an interrupted load."""
        self.start_print()
        self.pause()
        self.gcode('MMU_CHANGE_TOOL TOOL=0')
        self.assertEqual(self.mmu.filament_pos, FILAMENT_POS_LOADED)
        self.unload()
        self.assertResumes()

    def test_ordinary_pause_before_the_first_tool(self):
        self.start_print()
        self.gcode('PAUSE')
        self.assertResumes()

    def test_paused_after_the_print_unloaded(self):
        """An earlier pause, resumed with filament loaded, must not count."""
        self.start_print(0)
        self.pause()
        self.assertResumes()
        self.unload()
        self.pause()
        self.assertResumes()

    def fail_to_unload(self, command):
        from extras.mmu.mmu_utils import MmuError
        with patch.object(self.mmu, '_unload_tool', side_effect=MmuError('stuck')):
            self.gcode(command)
        self.assertTrue(self.mmu.is_mmu_paused())
        self.mmu.set_filament_pos_state(FILAMENT_POS_LOADED, silent=True)
        self.unload()                                       # user sorts it out

    def test_failed_unload_in_the_print(self):
        """E.g. in the end gcode. PRINT_END (heaters off) only runs if the print can be resumed."""
        self.start_print(0)
        self.fail_to_unload('MMU_UNLOAD')
        self.assertResumes()

    def test_failed_unload_before_a_gate_check(self):
        self.start_print(0)
        self.fail_to_unload('MMU_CHECK_GATE GATE=1')
        self.assertResumes()

    def test_failed_gate_check_before_the_first_tool(self):
        """MMU_CHECK_GATE in PRINT_START with the last print's tool still loaded."""
        self.start_print(0)
        self.gcode('MMU_CHECK_GATE TOOLS=3')                # gate 3 is empty
        self.assertTrue(self.mmu.is_mmu_paused(), self.hh.errors)
        self.assertEqual(self.mmu.filament_pos, FILAMENT_POS_UNLOADED)
        self.assertResumes()

    def test_the_next_print_starts_afresh(self):
        self.start_print(0)
        self.pause()
        self.unload()
        self.gcode('CANCEL_PRINT')
        self.hh.printer.lookup_object('pause_resume').is_paused = False
        self.clear_errors()
        self.start_print()
        self.pause()
        self.assertResumes()

    def test_outside_a_print(self):
        self.gcode('MMU_CHANGE_TOOL TOOL=0')
        self.gcode('PAUSE')
        self.unload()
        self.resume()
        self.assertEqual(self.mmu_issues(), [])
        self.assertTrue(self.restarted())

    def test_mmu_disabled(self):
        self.start_print(0)
        self.pause()
        self.unload()
        self.gcode('MMU ENABLE=0')
        self.resume()
        self.assertEqual(self.mmu_issues(), [])
        self.assertTrue(self.restarted())


class TestBypass(ResumeTestCase):
    # In bypass the filament can be fed by hand without Happy Hare knowing, so only a sensor that
    # sees nothing is a reason to refuse.
    PROFILE = 'tradrack'

    def pause_and_unload_in_bypass(self):
        self.gcode('MMU_SELECT_BYPASS')
        self.gcode('MMU_RECOVER LOADED=1')
        self.start_print()
        self.assertEqual(self.mmu.filament_pos, FILAMENT_POS_LOADED)
        self.pause()
        self.mmu.set_filament_pos_state(FILAMENT_POS_UNLOADED, silent=True)

    def path_sensors(self, state):
        self.mmu.sensor_manager.get_sensors_before = lambda *args, **kwargs: {'extruder': state}

    def test_no_sensor(self):
        self.pause_and_unload_in_bypass()
        self.path_sensors(None)
        self.assertResumes()

    def test_sensor_sees_filament(self):
        self.pause_and_unload_in_bypass()
        self.path_sensors(True)
        self.assertResumes()

    def test_sensor_sees_nothing(self):
        self.pause_and_unload_in_bypass()
        self.path_sensors(False)
        self.assertRefused()


if __name__ == '__main__':
    unittest.main()
