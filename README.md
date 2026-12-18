# IMU Sensor Fault Detection and Classification using Random Forest and k-Nearest Neighbours

Detects and classifies faults in the accelerometer and gyroscope of an MPU-9250 IMU with machine learning.
Two classifiers are implemented: a **Random Forest** and a **k-Nearest Neighbours (kNN)** model.
Every 2-second window of sensor data is labelled as one of:

| Class | Meaning |
|---|---|
| healthy | sensor works normally |
| bias | a constant offset is added to one axis |
| stuck | one axis freezes at a fixed value |
| drop | packets are lost, the whole sensor reads 0 |
| noise | one axis becomes much noisier than normal |

A drone's IMU is safety-critical: a few seconds of bad accelerometer or gyroscope data can make the attitude estimate wrong and crash the vehicle. Detecting *that* something is wrong, and *what kind* of fault it is, lets the flight controller react (ignore the sensor, switch to a backup, land).

---

## 1. Where the data comes from

The data is **real IMU data**, not simulated.

1. An **MPU-9250** (accelerometer + gyroscope + magnetometer) is read by an Arduino running the sketch from
   [EKF-Based-Sensor-Fusion-and-State-Estimation-for-Quadcopter-Localization / IMU_Fusion](https://github.com/humpriyam/EKF-Based-Sensor-Fusion-and-State-Estimation-for-Quadcopter-Localization/tree/main/imu_mega/IMU_Fusion).
2. That sketch calibrates the sensor before streaming:
   - gyroscope bias removed (sensor kept still),
   - accelerometer 6-side calibration (bias and gain),
   - magnetometer hard-iron / soft-iron calibration.
3. It then estimates **roll, pitch and yaw** in three ways: directly from accel + mag (trigonometry), with a **Complementary Filter (CF)**, and with a **quaternion Extended Kalman Filter (EKF)**.
4. **`imu_logger.m`** (MATLAB) receives the serial stream, converts raw counts to physical units, plots the angles live and saves everything to `data.csv`.
   It also needs `imu_convert.m` and `imu_prepare_simulink.m` from the same repository in the folder.
5. The recording used here was renamed to **`data1.csv`**: about 96 s, logged at about 17.9 Hz. The board was tilted in roll and pitch and turned in yaw, and in between it was **placed flat and still on the table** (start, end and between movements, about 43 % of the recording). In those still parts the gyroscope reads about 0 rad/s and the accelerometer about $[0,\,0,\,1]$ g, which gives the models a clean reference of what a healthy, motionless sensor looks like.

This project uses these columns of `data1.csv`:

| Columns | Unit | Used for |
|---|---|---|
| `ax_g, ay_g, az_g` | g | accelerometer (faults injected here) |
| `gx_rads, gy_rads, gz_rads` | rad/s | gyroscope (faults injected here) |
| `mx_uT, my_uT, mz_uT` | µT | magnetometer, used as a clean reference for yaw |

---

## 2. What the machine-learning part does (in simple words)

**Problem:** to train a classifier we need examples of faulty sensor data *with labels*. A real IMU rarely fails, and breaking it on purpose is not practical.

**Idea:** take the healthy recording and **damage copies of it on purpose** in MATLAB. Because we choose where each fault goes, every faulty sample comes with its correct label for free.

The pipeline:

1. **Fault injection.** In each copy of `data1.csv`, three random faults are added: a random type (bias, stuck, drop or noise), on a random axis, at a random time, for 3–8 s, with a random size. 300 copies are made.
2. **Cut into windows.** The signal is cut into 2 s windows that overlap by 50 %. Each window is one example for the classifier.
3. **Describe each window with numbers (features).** Instead of feeding raw samples, each window is summarised by 30 numbers that make faults easy to see, for example:
   - *standard deviation* goes up with noise and drops to 0 when a signal is stuck,
   - *frozen fraction* (how many samples did not change) catches stuck signals,
   - *maximum jump* between samples catches drops,
   - *accelerometer magnitude* should be about 1 g; a bias or a drop breaks this,
   - *attitude residuals* compare the angle change the gyroscope reports with the angle change seen by the accelerometer / magnetometer. On healthy data they agree; with a gyro bias they drift apart. This is the same physics the CF and EKF use.
4. **Train the classifiers.** The labelled windows are used to train a Random Forest and a kNN model.
5. **Test honestly.** Runs 1–240 are used for training and runs 241–300 only for testing, so the models are scored on data they have never seen.

### The two models

**Random Forest:** 100 decision trees, each trained on a random sample of the data. Every tree asks simple yes/no questions such as *"is the gyro standard deviation above 0.05?"* and the trees vote on the final class.

**k-Nearest Neighbours:** stores all training windows. A new window gets the class of its closest training window(s) in feature space. The features are standardised first so that no feature dominates the distance just because of its units, and the number of neighbours *k* is chosen on separate validation runs (191–240).

### Features in formulas

For one axis inside a window of $W = 36$ samples $x_1 \dots x_W$, with $\Delta x_j = x_j - x_{j-1}$:

- mean $\mu = \frac{1}{W}\sum_j x_j$
- standard deviation $\sigma = \sqrt{\frac{1}{W-1}\sum_j (x_j-\mu)^2}$
- frozen fraction $z = \frac{N_0}{W-1}$, where $N_0$ is the number of samples whose change $|\Delta x_j|$ is below $10^{-6}$ (the value did not change)
- maximum jump $J = \max_j |\Delta x_j|$

Attitude residual for roll (pitch and yaw are the same), for a window from $t_s$ to $t_e$ lasting $T_w$:

$$r_\phi = \frac{1}{T_w}\left|\big(\phi_a(t_e)-\phi_a(t_s)\big) - \int_{t_s}^{t_e}\dot\phi_g\,dt\right|$$

where $\phi_a$ is roll from the accelerometer, $\dot\phi_g$ is the roll rate computed from the gyroscope, and $r_\phi$ is in rad/s (close to 0 when the sensors agree).

---

## 3. Results (test runs 241–300, 5315 windows)

**Random Forest**

| Class | Recall |
|---|---|
| healthy | 99.6 % |
| bias | 91.9 % |
| stuck | 98.9 % |
| drop | 98.8 % |
| noise | 96.0 % |

Accuracy ≈ 99.1 %, macro-F1 ≈ 0.97

**k-Nearest Neighbours (k = 1)**

| Class | Recall |
|---|---|
| healthy | 99.8 % |
| bias | 64.3 % |
| stuck | 93.6 % |
| drop | 99.6 % |
| noise | 87.6 % |

Accuracy ≈ 97.6 %, macro-F1 ≈ 0.92

Macro-F1 is the average F1-score over the five classes. It is used because about 83 % of the windows are healthy, so plain accuracy would look good even for a model that always answers "healthy".

---

## 4. Requirements

- MATLAB with the **Statistics and Machine Learning Toolbox** (`fitcensemble`, `fitcknn`, `confusionchart`)
- For recording new data only: Arduino + MPU-9250 with the IMU_Fusion sketch, and `imu_logger.m` with its helper files

---

## 5. How to run

Put all files and `data1.csv` in one folder and set it as MATLAB's **Current Folder**.

| Step | Run | What it does |
|---|---|---|
| 0 (optional) | `imu_logger` | records a new `data.csv` from the Arduino; rename it, e.g. `data1.csv` |
| 1 | `inspect` | checks `data1.csv`: sample rate, gaps, still vs moving parts |
| 2 (optional) | `ml_step2_test` | injects one fault of each type and plots them |
| 3 | `ml_step4_dataset` | builds 300 faulty runs → `dataset.mat` |
| 4 | `ml_step5_train` | trains the Random Forest, prints precision / recall / F1, confusion chart, feature importance → `model.mat` |
| 5 | `ml_step7_timeline` | predicts on a new faulty run and plots true vs predicted class over time |
| 6 | `ml_step8_apply` | applies the Random Forest to any recorded CSV (set `csvFile` at the top) |
| 7 | `ml_step9_knn` | trains the kNN model, chooses *k*, prints results and confusion chart → `model_knn.mat` |

`dataset.mat`, `model.mat` and `model_knn.mat` are not in the repository; steps 3, 4 and 7 create them.

---

## 6. Files

| File | What it does |
|---|---|
| `data1.csv` | The healthy MPU-9250 recording (about 96 s, ~17.9 Hz) logged by `imu_logger.m`: calibrated accel, gyro and mag plus the CF and EKF angles. It contains tilting, yaw turns and still periods with the board flat on the table. |
| `extractFeatures.m` | Cuts the signal into 2 s windows with 50 % overlap and computes 30 features per window (mean, std, frozen fraction, max jump, accel/gyro magnitudes, attitude residuals). It also gives each window its label: healthy, bias, stuck, drop, noise, or "mixed" (ignored). |
| `imu_logger.m` | Reads the serial stream of the IMU_Fusion Arduino sketch, follows the calibration steps, plots roll/pitch/yaw live and saves every sample to `data.csv`. Needs `imu_convert.m` and `imu_prepare_simulink.m` from the IMU_Fusion repository. |
| `injectFault.m` | Adds one fault to one axis over a chosen time interval: bias (constant offset), stuck (frozen value), drop (sensor reads 0) or noise (extra random noise). Returns the faulty signal and a label for every sample. |
| `inspect.m` | First look at `data1.csv`: prints the number of samples, duration, sample rate and gaps, finds still and moving parts, and plots accel, gyro and accel magnitude. |
| `ml_step2_test.m` | Visual check of `injectFault.m`: puts one fault of each type into `data1.csv` at fixed times and plots faulty vs healthy signals with the labels. |
| `ml_step4_dataset.m` | Builds the training data: makes 300 copies of `data1.csv`, injects 3 random faults into each, extracts window features and saves everything to `dataset.mat`. |
| `ml_step5_train.m` | Trains the Random Forest (100 trees) on runs 1–240 and tests it on runs 241–300. Prints precision/recall/F1, shows the confusion chart and feature importance, and saves `model.mat`. |
| `ml_step7_timeline.m` | Creates a new faulty run with hand-picked faults that are not in the training set and plots the true vs predicted class of every window over time. |
| `ml_step8_apply.m` | Runs the trained Random Forest on any recorded CSV (set `csvFile` at the top). Plots the predicted class per window, raw and after a 3-window majority vote. |
| `ml_step9_knn.m` | Trains the k-Nearest Neighbours model: chooses *k* on validation runs 191–240, retrains on runs 1–240, tests on runs 241–300 and saves `model_knn.mat`. Run `ml_step5_train` first, because it also loads `model.mat`. |

---

## 7. Limitations

- All training data comes from **one healthy recording**; faults are injected in software. Recording more data with different motions would make the models more general.
- The injected faults are idealised models of real faults.
- A window is labelled at its end, so a fault is detected about 1–2 s after it starts.
- The magnetometer is assumed healthy and is used only as a reference.
