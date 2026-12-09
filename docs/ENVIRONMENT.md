# Reproducibility manifest

How the archived CARLA experiments were produced. Captured on the Udacity Ubuntu VM on
2026-12-09 with `project/capture_environment.sh --build` and `project/carla_info.py`.
Raw output: [`vm_capture/environment.txt`](vm_capture/environment.txt),
[`vm_capture/carla_info.txt`](vm_capture/carla_info.txt) and the logs in
[`vm_capture/logs/`](vm_capture/logs/). Nothing from the CARLA installation itself is committed.

## Machine

| | |
|---|---|
| OS | Ubuntu 20.04.6 LTS, kernel 5.15.0-1047-aws |
| CPU / RAM | 4 vCPU, 15 GiB, no swap |
| GPU | NVIDIA Tesla T4 (AWS), remote desktop through NICE DCV |
| Screen used for recordings | 1232 x 1232 (`DISPLAY=:1`) |

## Toolchain

| | |
|---|---|
| g++ | 9.4.0 (Ubuntu 9.4.0-1ubuntu1~20.04.2) |
| CMake / Make | 3.16.3 / GNU Make 4.2.1 |
| C++ standard | C++14 (`-std=c++14 -O3`, from `CMakeLists.txt`) |
| Python | 3.8.10 |
| Python packages | numpy 1.24.4, pandas 2.0.3, matplotlib 3.1.2 (system), pygame 2.5.2, imageio-ffmpeg 0.5.1 (screen recording), `carla` from `carla-0.9.9-py3.7-linux-x86_64.egg`, websocket-client |
| System libraries | libboost 1.71, libuv1-dev 1.34.2, libssl-dev 1.1.1f, zlib1g-dev 1.2.11, uWebSockets at commit `e94b6e1` (built by `install-ubuntu.sh`) |
| Vendored | Eigen 3.3.7, nlohmann/json 2.1.1, matplotlibcpp |

`websockets` (the asyncio package) is not installed and is not needed; the client uses `websocket-client`.

## CARLA

| | |
|---|---|
| Install | `/opt/carla-simulator` (launcher `CarlaUE4.sh`, no extra flags), headers and libraries in `/opt/carla-source` |
| Version | client and server report build `baf43b07`; the Python egg is named 0.9.9. The Udacity starter README names "0.9.9.4". I did not find a 0.9.9.4 string on the machine, so only the build hash and the egg name are stated here |
| Map | `Town03` (the client does not load a map; this is the server default) |
| Mode | asynchronous (`synchronous_mode False`, `fixed_delta_seconds None`), rendering on |
| Ego vehicle | spawned at `get_spawn_points()[1]` = (65.52, 7.81, 0.28), yaw 0.86 degrees; 265 spawn points in the map |
| Server port / controller port | 2000 / 4567 (controller now listens on 127.0.0.1 only) |

## Reproduce a run

```bash
git clone https://github.com/adebowalep/pid-vehicle-trajectory-tracking && cd pid-vehicle-trajectory-tracking/project
./install-ubuntu.sh                                   # uWebSockets, libuv, openssl, zlib, gnuplot
(cd pid_controller && cmake . && make)                # needs /opt/carla-source
./tests/run_tests.sh                                  # no CARLA needed
/opt/carla-simulator/CarlaUE4.sh                      # terminal 1, leave running
./run_experiment.sh runXX 90                          # terminal 2: 90 s run, logs in runs/runXX/
```

One run from a clean simulator, as used for the experiments (restarts CARLA, waits 40 s, runs,
archives, takes a screenshot):

```bash
STEER_KP=0.7 ./vm_experiment.sh runXX 90
```

Defaults are the selected gains. `REFERENCE_CLOCK=frame` restores the Udacity client's
frame-counting reference (see `CONTROLLER_EVALUATION.md`, problem B).

## Build and test evidence from the VM

* `vm_capture/logs/cmake.log`, `build.log`: the controller builds (`Built target pid_controller`,
  exit 0). The log has 13 warnings: 3 from CARLA/Boost headers, the rest in `main.cpp` (unused callback parameters and one signed/unsigned comparison, all inherited from the starter). `pid_controller.cpp` and `control_utils.h` compile with `-Wall -Wextra -Werror` in the tests.
* `vm_capture/logs/unit_tests.log`: `All control tests passed`, exit 0.

## Without CARLA

Everything below needs only a C++14 compiler and Python with numpy, pandas and matplotlib:

```bash
./project/tests/run_tests.sh                      # unit tests
SANITIZE=1 WERROR=1 ./project/tests/run_tests.sh  # with ASan/UBSan, warnings as errors
cd project && python3 analyze_runs.py --plots results/evaluation   # regenerate metrics and figures
```
