# Robot Localization Lab

A browser laboratory for differential-drive localization, sensor fusion and uncertainty. Compare a held GPS fix, encoder odometry, a linear Kalman filter, an EKF and a UKF on the same seeded observations.

## Run locally

Use Python 3.11 or newer. From this repository, create an isolated environment.

~~~sh
python -m venv .venv
~~~

Activate it with `.venv\Scripts\Activate.ps1` in PowerShell or `source .venv/bin/activate` in Bash. Then run

~~~sh
python -m pip install -r requirements.txt
python -m uvicorn server:app --host 127.0.0.1 --port 8763 --ws-max-size 67108864
~~~

Open [the simulator](http://127.0.0.1:8763/) in a modern browser. FastAPI serves the interface and the WebSocket endpoint together. Leave the server running. Opening the HTML file directly will bypass the backend. Stop with Ctrl+C. This is a local development application without user authentication. Keep it bound to loopback.

## Architecture

Each connection owns a robot, independent seeded sensors, three filters and a queue of measurement events. Python returns only new trajectory records alongside the current diagnostics. The browser retains history for plotting and CSV export. NumPy handles dense matrix arithmetic. SciPy solves factored positive-definite systems. Each filter implements its own prediction and correction.

`server.py` serves a fixed list of assets and dispatches ordered JSON commands at `/ws`. The existing HTML, CSS and Canvas frontend uses `client.js` for transport, `app.js` for controls and `view.js` for drawing. Benchmark jobs use a separate connection. Reloading starts a fresh session. Default parameters live in `settings.json`.

## Validation

~~~sh
python -m pytest -q
python benchmark.py
~~~

`reference.json` contains numerical outputs recorded from the previous JavaScript implementation. Compare the five state outputs after 200 ticks for every preset. `metrics.json` captures the original 30-second scores excluding machine-dependent runtime. Tests also check covariance symmetry and positive definiteness on each tick. The integration test loads the frontend and exchanges messages through FastAPI’s in-process WebSocket client.

| Timed workload | Original Node 24 | Python 3.14 |
|---|---:|---:|
| Ten scenarios × 600 ticks with all three filters | 2,197 ms | 4,620 ms |

Single local runs on Windows, excluding process startup, network and drawing. Python used NumPy 2.5.5 and SciPy 1.18.1. Timings vary with system load and include reporting overhead. They measure total batch runtime, not browser frame rate.

## Using the simulator

- Select a scenario and set the seed. Restart repeats the run. Initial covariance and initial position changes restart estimation. Other noise and tuning changes affect subsequent events.
- Drive with WASD or arrow keys. Click the grid for a sequence of waypoints. Drag diamonds to move known landmarks or use Add beacon. Obstacles and boundaries block forward motion while retaining rotation.
- Click **Step event** to pause and execute one prediction or a single queued sensor correction. Filter math shows the selected filter. While predicting, retained measurement details are labelled Last update. An IMU sample supplies acceleration to prediction and angular rate to correction.
- Use the legend to compare paths. The ellipse belongs to the selected filter. Orange circles are fixes. The green ray projects the most recent beacon reading using the current estimate.
- Benchmark 30 s starts a separate seeded run with the current settings, landmarks and path. Manual mode holds the currently pressed keys. Interactive outages already triggered in the live run are not replayed. Choose GPS blackout for a repeatable outage. Click Live results to return to live metrics. Both CSV buttons use the displayed comparison run. Trajectory export includes truth, each method's coordinates and position errors. Metrics CSV summarizes performance.

## Process and observation models

For wheelbase b and wheel speeds l and r, forward speed is $(l+r)/2$ and turn rate is $(r-l)/b$. Truth and odometry integrate constant wheel rates along a circular arc. With $d=\omega\Delta t/2$, the displacement is

$$v\Delta t\,\mathrm{sinc}(d)[\cos(\theta+d),\sin(\theta+d)]^T.$$

Truth drives the trajectory controller and observation generator. The filters only receive sensor samples, known beacon coordinates and configuration. Odometry integrates noisy wheels with a short hold. Each sensor has an independent seeded random stream. Gaussian errors use Box–Muller sampling. Encoders include right wheel scale drift and a sinusoidal left slip error. Gyro bias drifts linearly. GPS occasionally draws much larger errors. Beacon visibility depends on range and field of view. Drop probability applies per scheduled sensor packet. Sampling is quantized to the timestep and capped at one packet per sensor per tick.

### Linear KF

The state is $[x,y,v_x,v_y]^T$. In 2 × 2 blocks,

$$F=\begin{bmatrix}I&\Delta t I\\0&I\end{bmatrix},\quad
B=\begin{bmatrix}\Delta t^2 I/2\\\Delta t I\end{bmatrix},\quad H=[I\quad0].$$

This baseline assumes constant world velocity between GPS fixes. Its acceleration input is zero. Body-frame acceleration needs a rotation into world coordinates, so this model omits it and treats turns as process noise. It does not estimate yaw.

$$\hat x=Fx+Bu,\qquad P^-=FPF^T+Q.$$

A Gaussian estimate carries a mean and covariance. Propagating a perturbation through F gives the sandwich product. Independent disturbances add Q. Some directions may contract even as the overall position uncertainty grows.

$$y=z-H\hat x,\quad S=HP^-H^T+R,\quad SK^T=HP^-.$$

The residual contains both predicted and measurement uncertainty. For a scalar observation, $K=P^-/(P^-+R)$, so a noisy sensor moves the mean less. Cholesky triangular solves avoid forming an inverse. With $A=I-KH$ the Joseph update is

$$x^+=\hat x+Ky,\qquad P^+=AP^-A^T+KRK^T.$$

Correlations transfer information between variables. A GPS observation can correct velocity through position–velocity covariance.

### Nonlinear models

The EKF and UKF estimate $[x,y,\theta,v,\omega,b_g]^T$. The midpoint approximation uses $s=v\Delta t+a\Delta t^2/2$ and $\phi=\theta+\omega\Delta t/2$. Position increments by $s[\cos\phi,\sin\phi]^T$, heading by $\omega\Delta t$ and speed by $a\Delta t$. Turn rate and bias follow random walks. Heading and bearing residuals use atan2(sin δ, cos δ).

Wheel observations predict $v\mp b\omega/2$, gyro predicts $\omega+b_g$, and GPS observes position. A beacon at relative displacement $(d_x,d_y)$ predicts

$$h(x)=[\sqrt{d_x^2+d_y^2},\;\mathrm{atan2}(d_y,d_x)-\theta]^T.$$

The EKF replaces each mapping locally with its derivative. For example, differentiating the position increment with respect to heading gives $s[-\sin\phi,\cos\phi]^T$. The range row starts with $[-d_x/r,-d_y/r]$. The bearing row starts with $[d_y/r^2,-d_x/r^2,-1]$. The residual uses the nonlinear observation itself. Tests compare analytic columns to centered differences.

The UKF factors $P=LL^T$ and uses the mean plus symmetric offsets $\pm\sqrt{n+1}L_i$. For α = 1, κ = 1, β = 2 the central mean weight is $1/(n+1)$ and each side weight is $1/[2(n+1)]$. Add two to the central covariance weight. Propagate each point, average wrapped deviations about the central point, and accumulate weighted outer products. Solve $SK^T=P_{xz}^T$ and update covariance with $P^-=P_{prior}$ followed by $P^+=P^--KSK^T$. Affine wheel, GPS and gyro observations use exact linear moments. The nonlinear beacon update uses sigma points. The displayed UKF Jacobians are reference derivatives.

Every posterior is symmetrized and checked by Cholesky. A failed pivot triggers a diagonal shift based on the smallest eigenvalue. The positional covariance eigenvectors give ellipse directions. Its 95% Gaussian semi-axes are $\sqrt{5.991\lambda_i}$. Small ellipses can still be wrong under bias or underestimated noise.

## Reproducible results

Position RMSE in metres, one 30 s run per scenario, seed 42, 50 ms steps. The default figure eight uses 20 Hz wheels and IMU and 2 Hz GPS and beacons.

| Experiment | GPS hold | Wheels | KF | EKF | UKF |
|---|---:|---:|---:|---:|---:|
| Complementary sensors | 0.870 | 1.457 | 0.786 | 0.050 | 0.050 |
| High GPS noise | 2.858 | 1.457 | 2.064 | 0.996 | 1.006 |
| GPS blackout | 2.895 | 1.457 | 4.521 | 0.522 | 0.526 |
| Encoder drift | 0.870 | 14.427 | 0.786 | 0.132 | 0.131 |
| Gyro bias | 0.870 | 4.450 | 0.786 | 0.475 | 0.474 |
| Underestimated Q | 0.870 | 1.457 | 21.710 | 0.051 | 0.051 |
| Underestimated R | 0.870 | 1.457 | 5.581 | 0.088 | 0.088 |
| Poor starting pose | 0.870 | 1.457 | 0.801 | 0.050 | 0.050 |
| Sharp turns | 0.949 | 2.055 | 2.904 | 0.064 | 0.064 |
| GPS outliers | 2.656 | 1.457 | 0.861 | 0.049 | 0.049 |

The blackout disables beacons and drops GPS from approximately 8 to 18 seconds. EKF and UKF first returned below 0.5 m about 1.05 s after restoration. Recovery is a first crossing and does not imply sustained accuracy. Underestimating Q can make a filter reject legitimate fixes after a turn. Try disabling the GPS gate to isolate this effect.

The table reports time-sampled errors, current positional standard deviation norm and accumulated estimator runtime excluding rendering. GPS has no filter runtime. Missing metrics are blank. NEES is the full state error quadratic form solved against P. NIS uses the innovation and S before gating. Consistent expectations are the corresponding dimensions. Mixed measurement dimensions, temporal correlations and a single seed preclude a formal consistency conclusion.

## Architecture and limits

| Module | Responsibility |
|---|---|
| filters.py | KF, EKF, UKF, derivatives and measurement updates |
| sensors.py | Seeded streams, packet timing, visibility and outages |
| engine.py | Truth, controller, odometry, event queue, presets and scoring |
| view.js | Cartesian rendering, history and uncertainty plots |
| app.js | Input, live inspection, benchmark and CSV export |

This is a kinematic simulation with instantaneous wheel commands. Slip is modeled as disagreement between wheel readings and chassis motion. The autonomous reference controller uses truth to keep inputs comparable. It does not plan around obstacles. Acceleration is a held noisy input with approximate process covariance. Long outages, high curvature, landmark ambiguity near zero range and poor noise choices can break the Gaussian approximation. Landmarks are identified and surveyed. Manual actions and changes to parameters are not recorded for replay. Trajectory history is kept in memory until reset.
