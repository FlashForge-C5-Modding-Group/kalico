"""ACE commands without UNIT=, with one ACE and with several."""
import ast
import pathlib
import types
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]


class Error(Exception):
    pass


def load(path, class_name, names, namespace):
    tree = ast.parse((ROOT / path).read_text(encoding="utf-8"))
    body = next(n for n in tree.body
                if isinstance(n, ast.ClassDef) and n.name == class_name).body
    future = ast.ImportFrom(module="__future__",
                            names=[ast.alias(name="annotations")], level=0)
    methods = [n for n in body
               if isinstance(n, ast.FunctionDef) and n.name in names]
    exec(compile(ast.fix_missing_locations(
        ast.Module(body=[future, *methods], type_ignores=[])),
        str(path), "exec"), namespace)
    return [namespace[name] for name in names]


register, dispatch = load(
    "klippy/gcode.py", "GCodeDispatch",
    ["register_mux_command", "_cmd_mux"], {})
make_unit_optional, = load(
    "klippy/extras/AFC_ACE.py", "afcACE", ["_make_unit_optional"], {})


class UnitOptionalTest(unittest.TestCase):
    def setUp(self):
        self.gcode = types.SimpleNamespace(
            mux_commands={}, register_command=mock.Mock())
        self.handlers = {}
        register(self.gcode, "OTHER", "UNIT", "Turtle_1", mock.Mock())
        register(self.gcode, "SET_FAN", "FAN", "ACE_1", mock.Mock())

    def add(self, *units):
        for unit in units:
            self.handlers[unit] = mock.Mock()
            register(self.gcode, "AFC_ACE_TEMP_INFO", "UNIT", unit,
                     self.handlers[unit])
        for unit in units:  # klippy:connect, after every section is read
            make_unit_optional(
                types.SimpleNamespace(gcode=self.gcode, name=unit))

    def run_command(self, command="AFC_ACE_TEMP_INFO", **params):
        missing = object()

        def get(key, default=missing):
            value = params.get(key, default)
            if value is missing:
                raise Error("missing " + key)
            return value

        gcmd = types.SimpleNamespace(get=get, error=Error)
        dispatch(self.gcode, command, gcmd)
        return gcmd

    def test_the_only_unit_needs_no_name(self):
        self.add("ACE_1")
        gcmd = self.run_command()
        self.handlers["ACE_1"].assert_called_once_with(gcmd)
        self.run_command(UNIT="ACE_1")
        self.assertEqual(self.handlers["ACE_1"].call_count, 2)
        with self.assertRaisesRegex(Error, "not valid"):
            self.run_command(UNIT="ACE_2")

    def test_several_units_are_named(self):
        self.add("ACE_1", "ACE_2")
        with self.assertRaisesRegex(Error, "UNIT=ACE_1 or UNIT=ACE_2"):
            self.run_command()
        self.run_command(UNIT="ACE_2")
        self.handlers["ACE_1"].assert_not_called()
        self.handlers["ACE_2"].assert_called_once()

    def test_other_commands_are_left_alone(self):
        self.add("ACE_1")
        for command, key in (("OTHER", "UNIT"), ("SET_FAN", "FAN")):
            with self.assertRaisesRegex(Error, "missing " + key):
                self.run_command(command)


if __name__ == "__main__":
    unittest.main()
