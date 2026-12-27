"""
The camera values the Pi works with.

They are NOT set here: the survey planner sends them in the mission CSV (see its
public/camera.js). The converter saves them next to the mission file, and the
portal and the worker read them from there.

LEGACY_CAMERA is used only for older CSVs, which have no camera columns.
"""
import json
import math
import os

# CSV column -> (name, type). Same column names as the planner's camera.js.
CSV_COLUMNS = {
    "sensor_w_mm": ("sensor_width_mm", float),
    "sensor_h_mm": ("sensor_height_mm", float),
    "focal_mm": ("focal_length_mm", float),
    "image_w_px": ("image_width_px", int),
    "image_h_px": ("image_height_px", int),
}

# Raspberry Pi Camera v2, used by every CSV made before the camera was included
LEGACY_CAMERA = {
    "sensor_width_mm": 3.68,
    "sensor_height_mm": 2.76,
    "focal_length_mm": 3.04,
    "image_width_px": 3280,
    "image_height_px": 2464,
}

FULL_FRAME_DIAGONAL_MM = 43.27


def validate(camera):
    """Return a clean copy, or raise ValueError."""
    clean = {}
    for name, kind in CSV_COLUMNS.values():
        try:
            value = float(camera[name])
        except (KeyError, TypeError, ValueError):
            raise ValueError(f"Camera value missing or not a number: {name}")
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"Camera value must be > 0: {name} = {value}")
        if kind is int and value != int(value):
            raise ValueError(f"Camera value must be a whole number: {name} = {value}")
        clean[name] = kind(value)
    return clean


def from_csv_rows(header, rows):
    """Camera from the CSV's columns, or None if it has none of them (older CSV)."""
    present = [c for c in CSV_COLUMNS if c in header]
    if not present:
        return None
    missing = [c for c in CSV_COLUMNS if c not in header]
    if missing:
        raise ValueError(f"CSV camera columns missing: {', '.join(missing)}")
    index = {c: header.index(c) for c in CSV_COLUMNS}
    values = {tuple(row[i].strip() if i < len(row) else "" for i in index.values()) for row in rows}
    if len(values) != 1:
        raise ValueError("CSV camera values must be the same on every line")
    return validate({CSV_COLUMNS[c][0]: v for c, v in zip(index, values.pop())})


def focal_length_35mm(camera):
    diagonal = math.hypot(camera["sensor_width_mm"], camera["sensor_height_mm"])
    return round(camera["focal_length_mm"] * FULL_FRAME_DIAGONAL_MM / diagonal)


def path_for(mission_path):
    return mission_path + ".camera.json"


def save(mission_path, camera):
    path = path_for(mission_path)
    with open(path + ".tmp", "w", encoding="utf-8") as f:
        json.dump(camera, f)
    os.replace(path + ".tmp", path)


def load(mission_path):
    with open(path_for(mission_path), "r", encoding="utf-8") as f:
        return validate(json.load(f))
