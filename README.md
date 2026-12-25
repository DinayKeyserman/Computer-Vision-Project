# Drone Landing Pad Tracker

Detects and tracks a drone landing pad in video, and estimates its position relative to the camera in every frame. The pad is an A4 sheet (210 × 297 mm) marked with a large black X.

The project is written in C++17 with OpenCV and uses only classical computer vision, with no AI or machine learning. Full detection is too expensive to run on every frame, so the work is split between three processes: a video player, a fast tracker and a slow detector.

## Quick start

Runs on Linux or WSL. Read [Setup](#setup) first: you need the dependencies, the videos and the correct paths.

```bash
cmake -S . -B build                  # once
cmake --build build --target run     # compile and run
```

Type a video number (0-5) and press Enter. The other two processes start automatically.

## How it works

```mermaid
flowchart LR
    VP[video_player] -->|"frame timestamp (5555)"| FA[fast_algorithm]
    FA -->|"pose and overlay (5556)"| VP
    FA -->|"detection request (5557)"| SA[slow_algorithm]
    SA -->|"corners and confidence (5558)"| FA
    VP ==>|writes frames| SHM[(shared memory)]
    SHM ==>|reads frames| FA
    SHM ==>|reads frames| SA
```

| Process | Runs | What it does |
|---|---|---|
| `video_player` | Every frame | Reads the video, writes each frame to shared memory, waits for the fast algorithm's result and draws it on the video |
| `fast_algorithm` | Every frame | Tracks the four corners with Lucas-Kanade optical flow and calculates the pose with `solvePnP`. Asks for a new detection when tracking is lost |
| `slow_algorithm` | On request | Searches the whole frame for the pad and returns its four corners |

**Communication**

- **Frames** go through POSIX shared memory (`/DroneFrameMemory`), protected by a named semaphore (`/DroneFrameMutex`).
- **Messages** go through ZeroMQ PUSH/PULL sockets on `127.0.0.1`, ports 5555-5558.

**Detection (`slow_algorithm`)**

1. Grayscale, Gaussian blur, Canny edges, then external contours, checked from largest to smallest.
2. Keep a contour if its area is at least 5000 pixels and it simplifies to four corners.
3. Apply an adaptive threshold inside it, and accept it if the dark "ink" covers 2-50% of the area.
4. Sort the corners so that the long side of the sheet matches the 3D model.

**Losing and recovering tracking**

The fast algorithm drops the current track and requests a new detection when any of these happens:

- Optical flow loses one of the four corners.
- The average reprojection error is above 3.25% of the frame width (about 35 pixels).
- The distance is outside 0.2-6 m, or the pitch or yaw is 70° or more.

## Setup

### 1. Install the dependencies

Tested on Ubuntu 24.04 under WSL 2, with OpenCV 4.6 and ZeroMQ 4.3.5.

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config libopencv-dev libzmq3-dev cppzmq-dev
```

For the Python scripts (camera calibration and the performance graph):

```bash
sudo apt install python3-opencv python3-numpy python3-pandas python3-matplotlib
```

The video opens in a window, so a graphical display is required. On Windows 11, WSL provides one.

### 2. Add the videos

The videos are too large for the repository. Create a `Videos/` folder in the project root containing:

| Number | File | What it tests |
|---|---|---|
| 0 | `Direct_Approach.mp4` | Moving straight toward the pad, from about 4 m to 0.3 m |
| 1 | `Diagonal_Motion.mp4` | Moving at about 45° to the pad |
| 2 | `Altitude_Change.mp4` | Rising from about 0.4 m to 2 m and back down |
| 3 | `Rotation_Motion.mp4` | Sharp viewing angles |
| 4 | `Side-to-side.mp4` | Sideways movement at a constant height |
| 5 | `Distant_Pad_Exit_Entry.mp4` | A distant pad that leaves the frame and comes back |

To use your own video, note that the frame size is fixed at **1080 × 1920** (portrait) and that every frame is rotated by 180° after reading.

### 3. Check the paths

File locations are written in the code as `/mnt/c/Users/dinay/ComputerVisionAssignment/...`. If your project is somewhere else, change them in:

- `Processes/video_player.cpp`: the video files
- `Processes/fast_algorithm.cpp`: `calibration.yaml`
- `Camera_Calibration/calibration.py`: the calibration video and the output file

## Build and run

Run these from the project root, inside Linux or WSL.

| Task | Command |
|---|---|
| Configure (once) | `cmake -S . -B build` |
| Compile | `cmake --build build` |
| Compile and run | `cmake --build build --target run` |
| Run without compiling | `bash run.sh` |
| Run a specific video | `echo 3 \| bash run.sh` |

`run.sh` starts the processes in the required order: `video_player`, then `slow_algorithm`, then `fast_algorithm`. To wait a few seconds before starting `fast_algorithm`, use `FAST_DELAY=3 bash run.sh`. It also stops leftover processes from earlier runs, and stops everything when the video ends.

**Controls** (click the video window first): `Space` pauses and resumes, `q` quits.

### Running by hand

To see each process's output separately, open three terminals in `Processes/` and start them in this order:

```bash
./video_player       # terminal 1, always first: it creates the shared memory
./slow_algorithm     # terminal 2
./fast_algorithm     # terminal 3
```

Stop `slow_algorithm` and `fast_algorithm` with `Ctrl+C` when the video ends. They don't exit by themselves.

## Output

**On the video**

- Pad outline (green), corners (red) and center (blue)
- Status: valid, or invalid when tracking is lost
- Distance in meters
- Position `[x, y, z]` in meters, relative to the camera
- Orientation `[pitch, yaw, roll]` in degrees
- Confidence: `0.5 + pad area / frame area`, up to 0.99. It reflects how large the pad appears, not the probability that the detection is correct

**Files in `Processes/`**

- `performance_log.csv`: timestamp, confidence, reprojection error (-1 when not calculated) and tracking status for each frame. Overwritten on every run.
- `slow_algorithm.log` and `fast_algorithm.log`: process output, when started with `run.sh`.

To plot confidence and reprojection error over time for the last run:

```bash
cd Processes
python3 qualityGraph.py
```

## Camera calibration

`Camera_Calibration/calibration.yaml` contains the camera matrix and distortion coefficients of the camera used for the test videos. **Recalibrate if you use a different camera**, otherwise the distances and angles will be wrong.

1. Print or display `Camera_Calibration/pattern.jpeg`, a checkerboard with 9 × 6 inner corners. The script expects 24 mm squares, so change `SQUARE_SIZE` if yours are different.
2. Film it from various angles and save the video as `Camera_Calibration/Calibration_Vid.mp4`.
3. Run the script, which overwrites `calibration.yaml`:

   ```bash
   cd Camera_Calibration
   python3 calibration.py
   ```

## Project structure

```
├── CMakeLists.txt             Build configuration and the "run" target
├── run.sh                     Starts and stops the three processes
├── Camera_Calibration/
│   ├── calibration.py         Calculates the camera parameters
│   ├── calibration.yaml       Calibration result, loaded by fast_algorithm
│   └── pattern.jpeg           Checkerboard pattern
├── Processes/
│   ├── video_player.cpp
│   ├── fast_algorithm.cpp
│   ├── slow_algorithm.cpp
│   ├── qualityGraph.py        Plots performance_log.csv
│   └── performance_log.csv    Measurements from the last run
└── Videos/                    Test videos (not in the repository)
```

## Troubleshooting

| Problem | Solution |
|---|---|
| `Address already in use`, or the video freezes at the start | Processes from an earlier run are still active. `run.sh` stops them automatically. By hand: `pkill -x 'video_player\|slow_algorithm\|fast_algorithm'` |
| `Failed to open shared memory` | Start `video_player` first |
| `Failed to open the video file` | Check the `Videos/` folder and the paths in `video_player.cpp` |
| `fast_algorithm` exits immediately with no message | It can't open `calibration.yaml`. Check the path in `fast_algorithm.cpp` |
| CMake says to build inside Linux / WSL | You are running it on Windows. Open a WSL terminal |
| VS Code can't find `cmake` | Run "WSL: Reopen Folder in WSL" from the command palette |

## Limitations

- The pad should lie flat on a darker surface, with its whole outline visible.
- Fast movement or motion blur can break optical flow until the pad is detected again.
- The detector doesn't check the A4 proportions or the X shape itself, so another four-sided object with dark content can be mistaken for the pad.
- Very distant pads (under 5000 pixels in area) are not detected.
