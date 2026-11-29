"""Power-loss recovery keeps the macro variables a resume needs (notower)."""

import importlib
import json
import types
import unittest

plr = importlib.import_module('klippy.extras.power_loss_recovery')


class Printer:
    def __init__(self, macros):
        self.objects = dict(('gcode_macro ' + name, types.SimpleNamespace(variables=v))
                            for name, v in macros.items())

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)


class GCmd:
    def __init__(self):
        self.messages = []

    def respond_info(self, msg):
        self.messages.append(msg)


def recovery(printer, items=plr.DEFAULT_MACRO_VARIABLES):
    obj = plr.PowerLossRecovery.__new__(plr.PowerLossRecovery)
    obj.printer = printer
    obj.macro_variables = [tuple(item.split(':', 1)) for item in items]
    return obj


class MacroVariableTests(unittest.TestCase):
    def armed_notower(self):
        return {'armed': 1, 'grams': 0.05, 'temps': [260.0, 255.0, 220.0, 210.0],
                'densities': [1.27, 1.27, 1.26, 1.24], 'flow': 10.0}

    def test_notower_survives_the_state_file(self):
        saved = json.loads(json.dumps(
            recovery(Printer({'_OC_NOTOWER': self.armed_notower()}))._macro_variables()))
        self.assertNotIn('_OC_NOTOWER:flow', saved)
        printer = Printer({'_OC_NOTOWER': {'armed': 0, 'grams': 0.0, 'flow': 10.0,
                                           'temps': [0.0] * 4, 'densities': [0.0] * 4}})
        recovery(printer)._restore_macro_variables(GCmd(), saved)
        self.assertEqual(printer.lookup_object('gcode_macro _OC_NOTOWER').variables,
                         self.armed_notower())

    def test_missing_macro_is_skipped_and_reported(self):
        self.assertEqual(recovery(Printer({}))._macro_variables(), {})
        gcmd = GCmd()
        recovery(Printer({}))._restore_macro_variables(gcmd, {'_OC_NOTOWER:armed': 1})
        self.assertEqual(gcmd.messages, ['Could not restore _OC_NOTOWER:armed'])

    def test_value_json_cannot_hold_is_skipped(self):
        printer = Printer({'M': {'a': {1, 2}, 'b': 3}})
        self.assertEqual(recovery(printer, ['M:a', 'M:b'])._macro_variables(), {'M:b': 3})

    def test_bad_config_entry_is_rejected(self):
        printer = types.SimpleNamespace(
            get_reactor=lambda: None, lookup_object=lambda name: None)
        config = types.SimpleNamespace(
            error=ValueError, get_printer=lambda: printer,
            get=lambda option, default=None: default,
            getfloat=lambda option, default, **kw: default,
            getboolean=lambda option, default: default,
            getlist=lambda option, default: ['_OC_NOTOWER'])
        with self.assertRaises(ValueError):
            plr.PowerLossRecovery(config)


if __name__ == '__main__':
    unittest.main()
