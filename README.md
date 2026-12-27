# UAV Companion Computer

Raspberry Pi companion-computer software for autonomous UAV survey missions.

The system provides a local web portal for uploading survey waypoints, converts them into an ArduPilot/Mission Planner mission, uploads the mission to the flight controller over MAVLink, controls the Raspberry Pi camera, and saves geotagged survey images using flight-controller feedback.

## Related Project: Survey Mission Planner

This repository is the onboard software component of a complete UAV mapping workflow.

Survey routes are generated using the [UAV Survey Waypoint Generator](https://github.com/nickefs/citizen-drone-survey-planner-vercel).

It runs at [survey-planner.nefs.gr](https://survey-planner.nefs.gr). The resulting CSV mission is imported into the companion computer, converted to an ArduPilot-compatible format, and uploaded to the flight controller through MAVLink.

The companion computer also handles camera control, image capture, and geographic metadata recording.

## Main Features

- Local Flask web portal for mission upload and control
- Conversion of survey CSV waypoints to QGC WPL 110 / Mission Planner missions
- MAVLink mission upload to an ArduPilot-compatible flight controller
- Vehicle arming, AUTO-mode selection and mission start
- Distance-based or waypoint-based camera triggering
- Raspberry Pi camera control with auto or manual exposure
- Photo capture on MAVLink `CAMERA_FEEDBACK`
- EXIF GPS metadata and XMP drone attitude/altitude metadata
- Local Raspberry Pi workflow suitable for offline field operation

## Architecture

```text
Survey waypoint CSV
        |
        v
+----------------------+
|    Mission Portal    |
|       Flask UI       |
+----------+-----------+
           |
           | convert
           v
+----------------------+
| Mission Converter    |
| CSV -> QGC WPL 110   |
+----------+-----------+
           |
           | upload command
           v
+----------------------+
|      FC Worker       |
| MAVLink + Picamera2  |
+-----+-----------+----+
      |           |
      | MAVLink   | Camera
      v           v
Flight Controller   Survey Photos
      |
      | CAMERA_FEEDBACK
      v
EXIF GPS + XMP attitude metadata
```

## Project Structure

```text
citizen-drone-companion-computer/
├── src/
│   ├── camera_info.py
│   ├── converter_to_mission.py
│   ├── fc_worker.py
│   ├── mission_info.py
│   └── mission_portal.py
├── config/
│   └── drone_xmp.config
├── scripts/
│   ├── mission_script2.sh
│   ├── run_local.sh
│   └── setup_rpi.sh
├── docs/
│   └── CHANGES.md
├── tests/
│   └── ground_camera_metadata_test.py
├── requirements.txt
├── .gitignore
└── README.md
```

## Runtime Components

### `mission_portal.py`

Runs a local Flask interface on port `8000`. It allows the operator to:

- upload a waypoint CSV
- select camera-trigger mode
- configure camera exposure
- generate/download the mission file
- upload the mission to the FC worker
- start the autonomous mission
- finish the local session

### `converter_to_mission.py`

Converts CSV survey waypoints into a Mission Planner-compatible `QGC WPL 110` mission.

It supports:

- TAKEOFF
- survey navigation waypoints
- flight-speed command
- distance-based camera triggering
- waypoint-based camera triggering
- RTL by default or LAND at the final waypoint
- photo spacing from the planner's CSV (`trigger_m`); older CSVs without it use the camera geometry and 25% overlap

### `camera_info.py`

Reads and checks the camera values the planner puts in the CSV (sensor size, focal length and photo size). They are saved next to the mission file and used by the portal and the worker, so the Pi has no camera settings to edit. For older CSVs without these columns the Raspberry Pi Camera v2 is assumed and a warning is shown.

### `mission_info.py`

Calculates the mission summary shown in the portal: path length, estimated flight time, number of photos, ground resolution and photo footprint.

### `fc_worker.py`

Maintains the connection to the flight controller and camera.

It is responsible for:

- MAVLink connection over `/dev/serial0`
- setting the photo size sent by the planner, before the mission goes to the flight controller
- mission upload
- arming
- switching to AUTO mode
- starting the mission
- listening for `CAMERA_FEEDBACK`
- capturing Raspberry Pi camera images
- writing GPS EXIF metadata
- writing drone XMP altitude and attitude metadata

## Raspberry Pi Requirements

The project is intended for Raspberry Pi OS with:

- Raspberry Pi camera and Picamera2
- ArduPilot-compatible flight controller
- UART connection to the flight controller
- Python 3
- ExifTool

Python dependencies are listed in `requirements.txt`.

Picamera2 is normally installed through Raspberry Pi OS packages rather than PyPI.

## Installation

Create a virtual environment with access to system packages:

```bash
python3 -m venv --system-site-packages /home/pi/venvs/drone
source /home/pi/venvs/drone/bin/activate
pip install -r requirements.txt
```

Install Raspberry Pi camera packages and ExifTool through the OS package manager as required.

A provisioning helper is included. It installs the packages, creates the Wi-Fi hotspot and enables a
`drone-mission` service that starts the hotspot, worker and portal on every boot:

```bash
HOTSPOT_PASSWORD='choose-a-password' ./scripts/setup_rpi.sh
```

## Run

After provisioning, everything starts on boot from `scripts/mission_script2.sh` and the portal is at
`http://192.168.4.1:8000` on the `Pi-Upload` hotspot.

To run without the hotspot (for example on the bench), from the repository root:

```bash
chmod +x scripts/run_local.sh
./scripts/run_local.sh
```

The web portal is then available on port `8000`.

See `docs/CHANGES.md` for what changed in each release. In distance mode the camera is switched on when the drone reaches each `SurveyEntry` and takes one photo there.

## Ground Test

Remove the propellers. The test listens to the flight controller, takes a photo for each camera trigger and checks its metadata. From the repository root on the Pi:

```bash
sudo systemctl stop drone-mission
/home/pi/venvs/drone/bin/python tests/ground_camera_metadata_test.py --worker src/fc_worker.py
```

When it says Ready, use **Trigger Camera NOW** in Mission Planner.

## Status

The camera and photo-spacing changes of 26 December 2026 were checked on a computer only. **They have not been run on a Raspberry Pi or flown yet.** Test on the ground, propellers off, before flying.

## Data Flow

1. The operator uploads a waypoint CSV through the portal.
2. The converter generates a `.waypoints` mission file.
3. The portal sends an upload command to the FC worker.
4. The worker uploads the mission to the flight controller.
5. The operator starts the flight from the portal.
6. The worker arms the vehicle, selects AUTO mode and starts the mission.
7. During flight, `CAMERA_FEEDBACK` messages trigger image capture.
8. GPS position, altitude and aircraft attitude are written into each image.
9. When the mission finishes and the vehicle disarms, capture stops and control returns to portal mode.

## Notes

This repository contains the Raspberry Pi / companion-computer side of the UAV system. Survey-area geometry and waypoint generation are handled by the [survey planner](https://github.com/nickefs/citizen-drone-survey-planner-vercel).

Hardware configuration, ArduPilot parameters and serial-port mapping depend on the specific UAV setup.
