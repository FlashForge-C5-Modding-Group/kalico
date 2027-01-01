# Which Spoolman spool an NFC tag is on, by the UID of the tag's chip
#
# OpenCubic's ACE firmware reports it (ACE 2 Pro 1.0.8, ACE Pro 1.1.3 and newer).
# Two spools of the same filament have the same SKU, but never the same UID. One
# file for all ACE units, as a spool can go into another one.
#
# Copyright (C) 2027 OpenCreator
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import re

from klippy.extras.latest_file_writer import LatestFileWriter

_UID = re.compile(r"[0-9A-F]{8}(?:[0-9A-F]{6})?")


def chip_uid(value):
    """The UID as the firmware sends it, 4 or 7 bytes in hex, or '' for anything
    else: no tag, or firmware that doesn't report it."""
    return value if isinstance(value, str) and _UID.fullmatch(value) else ""


class TagSpools:
    def __init__(self, path):
        self.path = path
        self._writer = None
        try:
            with open(path) as f:
                saved = json.load(f)
            self._spools = {uid: int(spool) for uid, spool in saved.items() if chip_uid(uid)}
        except (OSError, ValueError, TypeError, AttributeError):
            self._spools = {}

    def get(self, uid):
        return self._spools.get(uid)

    def set(self, uid, spool_id):
        if self._spools.get(uid) == spool_id:
            return False
        self._spools[uid] = spool_id
        if self._writer is None:
            self._writer = LatestFileWriter(self.path, "afc_ace_tag_spools")
        self._writer.submit(json.dumps(self._spools, indent=1, sort_keys=True))
        return True

    def close(self):
        writer, self._writer = self._writer, None
        if writer is not None:
            writer.close()
