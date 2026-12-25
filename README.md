# Drumska Strela | Driver Input Generator

Offline open-loop test scenarios for Python 3.10+. Open this folder in VS Code. Select the .venv interpreter and press F5 with the Python Debugger extension for an oval.

## Windows PowerShell

    python -m venv .venv
    .\.venv\Scripts\Activate.ps1
    python -m pip install -r requirements.txt

If activation is disabled, use .\.venv\Scripts\python.exe instead of python in each command.

## macOS / Linux

    python3 -m venv .venv
    source .venv/bin/activate
    python -m pip install -r requirements.txt

## Run from the project root

    python -m unittest -v
    python driver.py tracks/acceleration.csv --open
    python driver.py tracks/oval.csv --closed
    python driver.py tracks/slalom.csv --open --end 0
    python driver.py tracks/slalom.csv --open --start 3 --end 2 --vmax 15 --out runs
    python driver.py --help

These synthetic examples are a 75 m straight, ellipse and sinusoid. None is an official track. Supply ordered planar coordinates in metres with header x,y. No GPS degrees. Closed paths may repeat the first point at the end. Each run prints a unique directory, sample count, duration in seconds and final speed in m/s.

| Option | Default | Meaning |
|---|---:|---|
| --wheelbase | 1.6 | m, matches vehicleParams.L in the supplied initialization script |
| --ratio | 5 | steering wheel angle / equivalent road-wheel angle |
| --wheel-limit | 30 | absolute road-wheel limit in degrees |
| --mu | 1.2 | effective lateral friction coefficient |
| --vmax | 30 | m/s |
| --accel / --decel | 4 / 7 | positive magnitudes in m/s^2 |
| --ds | 0.1 | nominal chord parameter spacing in m |
| --dt | 0.01 | output interval in seconds |
| --start / --end | 0 / free | exact boundary speeds in m/s |

Defaults are illustrative, with no claim of measured vehicle performance. Consecutive duplicates are removed. A natural or periodic cubic spline interpolates the points without noise filtering. The grid includes extra subdivisions per input segment. Chord sums approximate arc length. Signed curvature is (x'y'' - y'x'') / (x'^2 + y'^2)^1.5. Positive means left in right-handed XY. Equivalent front angle is atan(wheelbase * curvature). Excess steering is rejected at checked samples. Inspect noisy, sparse or crossing tracks and refine ds to check convergence. Between-sample extrema can escape checks.

Speed at grid nodes is capped by min(vmax, sqrt(mu*9.81/max(abs(curvature),1e-12))). Forward acceleration and backward braking passes bound squared speed changes by 2*a*ds. A closed path runs once with no periodic speed constraint. Segment duration is 2*ds/(v0+v1). Constant segment acceleration is (v1^2-v0^2)/(2*ds). Output starts at zero and includes the exact finish, so the last interval may be shorter. The endpoint retains the last segment acceleration command. Stop playback there.

## Files and MATLAB

Each run contains driver_inputs.csv and driver_inputs.mat with identical numeric columns (MAT doubles N by 1), driver_inputs.m generated from adapter.m, driver_inputs.png and track_profile.png.

| Fields | Units |
|---|---|
| t | s |
| s, x, y | m |
| curvature | 1/m |
| v_ref, a_ref | m/s, m/s^2 |
| wheel_angle_deg, steering_deg | degrees at equivalent road wheel and steering wheel respectively |
| throttle, brake | 0 to 1, positive or negative acceleration magnitude divided by its limit |

Zero acceleration requests zero pedals. Reference velocity is a plan only. Drag, drivetrain response, steering rate, combined tire limits and feedback are absent. Actual speed and trajectory may differ. Calibrated pedal maps, track boundaries and closed-loop control are future work.

Run check_adapter from this folder in MATLAB to check all three example exports before initializing the model. It requires at least three runs in runs/. For a single simulation run the team's initialization first in its usual directory (IzdvajanjeUglova.m clears the workspace). Then run the chosen generated script from the base workspace, for example

    run('C:\path\to\run\driver_inputs.m')

The script locates the adjacent MAT file via mfilename. It defines driverData, driverStopTime in seconds, driverSteering (deg), driverSteeringRad (rad), driverThrottle and driverBrake (dimensionless). The four commands are timeseries. Use linear steering interpolation and zero-order hold for pedals. Set Stop Time to driverStopTime and Start Time to 0. Match initial conditions separately for nonzero starts.

## Model_Vinf (1).slx integration, provisional

Static inspection only. No Portimao script was present. No model files were edited. MATLAB R2025b startup failed with MathWorks service error 5202. Python readback does not verify Simulink compatibility.

1. In a working copy, replace the top-level Step feeding the positive Sum input with From Workspace. Preserve the zero subtraction and Transfer Fcn if retaining the existing lag. Its output feeds Model vozila / Delta then Uglovi tockova / Delta_volan. Use steering wheel angle, never wheel_angle_deg. Existing Step requests 10*pi/180 at 15 s. The saved solver is ode45 with stop time 30 s. Its stored FixedStep value 0.01 does not establish a fixed input sample rate.
2. Verify units before driving the model. The raw steering_wheel table reaches -148.5 and steer_left and steer_right look degree-valued. The initialization reads them directly, while downstream sin and cos require radians. If all three columns are confirmed degrees, convert all three workspace arrays once with deg2rad after initialization and use driverSteeringRad. If breakpoints remain degrees and outputs are converted to radians, use driverSteering. Check breakpoint coverage, neutral offset, turn sign and both front angles at a known small input before a full run. The constant ratio is an approximation of this nonlinear table.
3. There are no external pedal ports. Add two From Workspace sources with interpolation disabled for driverThrottle and driverBrake in a test harness. Feed a team-approved torque controller with pedal scaling, speed dependence, braking distribution and torque limits. Route its four outputs through a named bus into Dinamika tockova / WheelTorques (port 2), matching T_fl, T_fr, T_rl, T_rr. Confirm units and signs with the team. The internal Step and Step1 sum is no pedal interface. Never wire normalized pedals straight to wheel torques. Without this controller only the input traces and steering connection can be tested.

## Skidpad

Run `python skidpad.py` or use Run Python File in VS Code. Keep driver.py and adapter.m alongside it. Each run generates its own skidpad.csv plus the five standard outputs in runs/skidpad-*. The synthetic open traversal uses a 15 m entry, two right laps and two left laps at nominal radius 9.125 m, then a 20 m exit to rest. Gaussian smoothing rounds the transitions. Duration includes entry and exit and is not a competition score.

