import os

import pytest


def test_import_extra(monkeypatch):
    from klippy import import_test

    # AFC's modules import each other as extras.*, as Klippy runs them
    monkeypatch.syspath_prepend(
        os.path.join(os.path.dirname(__file__), os.pardir, "klippy"))
    with pytest.raises(SystemExit):
        import_test()
