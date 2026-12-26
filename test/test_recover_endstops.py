import pathlib
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).parents[1]))

from klippy import mcu as klippy_mcu
from klippy.extras import query_endstops


class RecoverEndstopsTest(unittest.TestCase):
    def make_endstop(self, supported):
        mcu = mock.Mock(non_critical_disconnected=False)
        mcu.create_oid.return_value = 7
        mcu.try_lookup_command.return_value = (
            mock.Mock() if supported else None)
        self.commands = {}
        mcu.lookup_command.side_effect = (
            lambda fmt, cq=None: self.commands.setdefault(
                fmt.split()[0], mock.Mock()))
        with mock.patch.object(klippy_mcu, "TriggerDispatch"):
            endstop = klippy_mcu.MCU_endstop(
                mcu, {"pin": "PD0", "pullup": 0, "invert": 0})
        endstop._build_config()
        return endstop

    def recover(self, endstops, estops=()):
        query = query_endstops.QueryEndstops.__new__(
            query_endstops.QueryEndstops)
        query.printer = mock.Mock()
        query.printer.lookup_objects.return_value = list(estops)
        query.endstops = endstops
        gcmd = mock.Mock()
        query.cmd_RECOVER_ENDSTOPS(gcmd)
        return gcmd.respond_info.call_args[0][0]

    def test_supported_board_is_told_to_recover(self):
        endstop = self.make_endstop(True)
        self.assertEqual(self.recover([(endstop, "z")]), "RECOVER_ENDSTOPS: z")
        self.commands["endstop_recover_state"].send.assert_called_once_with(
            [7])

    def test_board_without_the_command_is_not_reported(self):
        endstop = self.make_endstop(False)
        self.assertEqual(self.recover([(endstop, "x")]),
                         "RECOVER_ENDSTOPS: none support it")
        self.assertNotIn("endstop_recover_state", self.commands)

    def test_level_board_is_reached_through_e_stop(self):
        endstop = self.make_endstop(True)
        self.assertEqual(
            self.recover([], [("e_stop Z", mock.Mock(mcu_probe=endstop))]),
            "RECOVER_ENDSTOPS: e_stop Z")


if __name__ == "__main__":
    unittest.main()
