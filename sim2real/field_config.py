"""Canonical read-only competition geometry shared by browser modes."""
from pathlib import Path
import json

FIELD = Path(__file__).resolve().parent.parent / "algorithm/car_ws/maps/competition_v1/zones.json"

def load_field():
    try:
        value = json.loads(FIELD.read_text(encoding="utf-8"))
        if (value.get("field_size") != [2.4, 2.4] or
                len(value["yellow"]) != 4 or len(value["blue"]) != 2 or
                len(value["work"]) != 2 or
                len(value["storage_rings"]) != 3 or len(value["process_rings"]) != 3):
            return None
        return value
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        return None
