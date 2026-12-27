#!/usr/bin/env python3
"""One-shot, props-off camera/metadata test for SciDrones Upload_fixed.

Run on the Raspberry Pi while the normal fc_worker.py is stopped. The script
only listens on the FC serial port; Mission Planner sends the camera trigger.
"""

import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time


def load_worker(path):
    spec = importlib.util.spec_from_file_location("scidrones_fc_worker", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load worker: {path}")
    sys.path.insert(0, str(Path(path).resolve().parent))   # so the worker finds camera_info.py
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def worker_is_running():
    """Avoid competing with the production worker for serial and camera."""
    for proc in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            if int(proc.parent.name) == os.getpid():
                continue
            args = [a.decode(errors="replace") for a in proc.read_bytes().split(b"\0") if a]
            if any(Path(a).name == "fc_worker.py" for a in args):
                return True
        except (OSError, ValueError):
            pass
    return False


def rational(value):
    return value[0] / value[1]


def gps_degrees(parts, ref):
    value = rational(parts[0]) + rational(parts[1]) / 60 + rational(parts[2]) / 3600
    return -value if ref in (b"S", b"W") else value


def verify_metadata(worker, photo, feedback):
    exif = worker.piexif.load(str(photo))
    gps = exif["GPS"]
    exif_ifd = exif["Exif"]
    lat = gps_degrees(gps[worker.piexif.GPSIFD.GPSLatitude], gps[worker.piexif.GPSIFD.GPSLatitudeRef])
    lon = gps_degrees(gps[worker.piexif.GPSIFD.GPSLongitude], gps[worker.piexif.GPSIFD.GPSLongitudeRef])
    alt = rational(gps[worker.piexif.GPSIFD.GPSAltitude])
    if gps[worker.piexif.GPSIFD.GPSAltitudeRef] == 1:
        alt = -alt
    stamp = exif_ifd[worker.piexif.ExifIFD.DateTimeOriginal].decode()
    expected_stamp = time.strftime("%Y:%m:%d %H:%M:%S", time.gmtime(feedback["utc_sec"]))

    config = worker.XMP_CONFIG_PATH
    xmp_tags = ("AbsoluteAltitude", "RelativeAltitude", "FlightYawDegree", "FlightPitchDegree", "FlightRollDegree", "GimbalYawDegree", "GimbalPitchDegree", "GimbalRollDegree")
    command = ["exiftool", "-config", config, "-j", "-n", "-G1"]
    command += [f"-XMP-drone:{tag}" for tag in xmp_tags]
    command.append(str(photo))
    xmp = json.loads(subprocess.check_output(command, text=True))[0]
    expected_xmp = {
        "AbsoluteAltitude": feedback["alt_msl"],
        "RelativeAltitude": feedback["alt_rel"],
        "FlightYawDegree": feedback["yaw"],
        "FlightPitchDegree": feedback["pitch"],
        "FlightRollDegree": feedback["roll"],
        "GimbalYawDegree": 0.0,
        "GimbalPitchDegree": -90.0,
        "GimbalRollDegree": 0.0,
    }
    checks = {
        "EXIF GPS latitude": math.isclose(lat, feedback["lat"], abs_tol=0.00001),
        "EXIF GPS longitude": math.isclose(lon, feedback["lon"], abs_tol=0.00001),
        "EXIF GPS altitude": math.isclose(alt, feedback["alt_msl"], abs_tol=0.01),
        "EXIF DateTimeOriginal": stamp == expected_stamp,
        "EXIF GPS date": gps[worker.piexif.GPSIFD.GPSDateStamp].decode() == expected_stamp[:10],
    }
    gps_time = gps[worker.piexif.GPSIFD.GPSTimeStamp]
    expected_time = time.gmtime(feedback["utc_sec"])
    checks["EXIF GPS time"] = (
        math.isclose(rational(gps_time[0]), expected_time.tm_hour, abs_tol=0.001)
        and math.isclose(rational(gps_time[1]), expected_time.tm_min, abs_tol=0.001)
        and math.isclose(rational(gps_time[2]), expected_time.tm_sec + feedback["utc_usec"] / 1_000_000, abs_tol=0.002)
    )
    for tag, expected in expected_xmp.items():
        actual = xmp.get(f"XMP-drone:{tag}")
        try:
            checks[f"XMP {tag}"] = math.isclose(float(actual), expected, abs_tol=0.001)
        except (TypeError, ValueError):
            checks[f"XMP {tag}"] = False

    for name, passed in checks.items():
        print(f"{'PASS' if passed else 'FAIL'}  {name}")
    print(f"Feedback GPS: {feedback['lat']:.7f}, {feedback['lon']:.7f}; altitude {feedback['alt_msl']:.2f} m")
    print(f"EXIF GPS:     {lat:.7f}, {lon:.7f}; altitude {alt:.2f} m")
    print(f"Time source: {feedback['time_source']}")
    if feedback["lat"] == 0 and feedback["lon"] == 0:
        print("WARNING: FC reported 0,0. Metadata was written, but GPS position is not valid.")
    if feedback["time_source"] != "fc_utc":
        print("WARNING: FC had no valid UTC; the Pi clock was used. Verify the Pi clock before relying on timestamps.")
    return all(checks.values()) and not (feedback["lat"] == 0 and feedback["lon"] == 0) and feedback["time_source"] == "fc_utc"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", default="/home/pi/fc_worker.py", help="Path to Upload_fixed fc_worker.py")
    parser.add_argument("--serial", default="/dev/serial0", help="Flight controller MAVLink serial device")
    parser.add_argument("--baud", type=int, default=57600)
    parser.add_argument("--timeout", type=float, default=60, help="Seconds to wait for one CAMERA_FEEDBACK")
    parser.add_argument("--output", default="/home/pi/metadata_test", help="Directory for test JPEGs")
    args = parser.parse_args()

    if worker_is_running():
        raise RuntimeError("fc_worker.py is running. Stop the normal drone-mission service before this test.")
    worker = load_worker(args.worker)
    from picamera2 import Picamera2
    from pymavlink import mavutil

    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    camera = Picamera2()
    master = None
    try:
        camera.configure(camera.create_still_configuration(main={"size": tuple(camera.sensor_resolution)}))
        camera.start()
        camera.set_controls({"AeEnable": True})
        time.sleep(1)
        master = mavutil.mavlink_connection(args.serial, baud=args.baud)
        print("Ready. In Mission Planner, use Trigger Camera NOW once. No arm or mission start.", flush=True)
        deadline = time.monotonic() + args.timeout
        msg = None
        while time.monotonic() < deadline:
            msg = master.recv_match(type="CAMERA_FEEDBACK", blocking=True, timeout=1)
            if msg is not None:
                break
        if msg is None:
            print("FAIL  No CAMERA_FEEDBACK reached this Pi serial link within the timeout.")
            return 2

        feedback = worker.feedback_to_dict(msg)
        suffix = time.strftime("%Y%m%d_%H%M%S", time.gmtime(feedback["utc_sec"]))
        photo = output / f"metadata_test_{suffix}_{feedback['utc_usec']:06d}.jpg"
        camera.capture_file(str(photo))  # same capture method as the flight worker
        worker.write_exif_and_xmp_from_feedback(str(photo), feedback)
        print(f"JPEG: {photo}")
        return 0 if verify_metadata(worker, photo, feedback) else 1
    finally:
        if master is not None:
            master.close()
        camera.stop()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"FAIL  {exc}", file=sys.stderr)
        sys.exit(1)
