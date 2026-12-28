# Navigation Algorithms

This document describes the current source implementation, not a claim of measured navigation performance. Relevant code is in `ros2_ws/src/gps_denied_nav/src/`.

## Frames and notation

The fusion state uses local east, north, up (ENU) axes in metres. The IMU supplies a quaternion and specific force in the body frame. `q` rotates body vectors into world coordinates in `sensor_fusion.cpp`; `nav_math.hpp` uses Eigen quaternions in the same body-to-world convention. Time values are simulation message timestamps in seconds. The image has 640 columns and 480 rows; image displacement `du` is positive right and `dv` positive down.

## IMU initialization and gravity compensation

The fusion node waits for 500 qualifying IMU samples while the aircraft appears stationary. A sample is accepted only when recent pressure is available, angular-rate magnitude is at most 0.06 rad/s, and measured specific-force magnitude is within 0.6 m/s² of 9.8 m/s². With measured body specific force \(f_b\) and body-to-world attitude \(q\), the implemented residual accelerometer bias average is

\[
\hat b_f=\frac{1}{M}\sum_{j=1}^{M}\left(f_{b,j}-q_j^{-1}\begin{bmatrix}0\\0\\g\end{bmatrix}\right),\qquad M=500.
\]

The same samples initialize reference pressure \(p_0\). The implementation does not estimate gyro bias. During operation it rotates bias-corrected specific force into ENU and subtracts the upward gravity vector:

\[
a_{ENU}=R(q)(f_b-\hat b_f)-\begin{bmatrix}0\\0\\g\end{bmatrix}.
\]

This depends on valid Gazebo IMU attitude and the stated sign/frame convention. Bad orientation covariance, invalid values, time reversal, or an IMU gap over 100 ms causes the node to stop processing and request a restart on the ground.

## Independent-axis inertial Kalman filters

`nav_math.hpp` stores each axis state as

\[
x=\begin{bmatrix}p&v&b_a\end{bmatrix}^T,
\]

where position is metres, velocity m/s, and residual acceleration bias m/s². For interval \(\Delta t\) and measured acceleration \(a\), the constant-bias model is

\[
F=\begin{bmatrix}1&\Delta t&-\frac{1}{2}\Delta t^2\\0&1&-\Delta t\\0&0&1\end{bmatrix},\quad
B=\begin{bmatrix}\frac{1}{2}\Delta t^2\\\Delta t\\0\end{bmatrix},\quad
x^- = Fx + Ba.
\]

Covariance prediction is `P = F P Fᵀ + 0.25 B Bᵀ`, with an additional `0.0001 * dt` added to the bias variance. For a scalar observation \(z=H_kx+\nu\), where \(H_k\) selects state entry \(k\), the implementation gates innovations using

\[
(z-x_k)^2 < 25(P_{kk}+R),
\]

then performs a scalar Kalman update with \(K=P_{:,k}/(P_{kk}+R)\). East, north, and up use independent filters; cross-axis covariance is omitted.

## Pressure-derived height

`height(pa,p0)` uses the standard-atmosphere barometric relation

\[
h=44330\left(1-\left(\frac{p_a}{p_0}\right)^{0.190295}\right)\;\mathrm{m}.
\]

Pressure observations are accepted only between 20,000 and 120,000 Pa, then update the vertical position with variance 0.25 m². Pressure is a relative altitude observation referenced to the stationary initialization pressure; this is not an independently validated absolute altitude source.

## Camera projection onto flat ground

`nav_math.hpp::ground` models the camera offset as `(0, 0, -0.05)` m in the body frame and constructs a ray from image displacement using 320 px as focal length (corresponding to the configured 90° horizontal FOV at 640 px width). After rotating the camera offset and ray by attitude `q`, it intersects the ray with a horizontal plane `h` metres below the aircraft. The function rejects height below 5 m and rays that are too oblique (`ray.z() > -0.45`). It returns horizontal world-plane offsets from the aircraft in metres.

This is a pinhole/flat-plane model. It does not account for a calibrated lens model, terrain relief, rolling shutter, camera flex, or changing camera intrinsics.

## Optical-flow feature tracking

`visual_odometry.cpp` performs these operations for consecutive images:

1. Convert ROS images to `mono8` through `cv_bridge`.
2. Detect up to 400 Shi–Tomasi corners (`qualityLevel=0.01`, minimum spacing 10 px). Reject if fewer than 20 are found.
3. Track points with pyramidal Lucas–Kanade (`21 × 21` window, 3 pyramid levels) forward and backward; retain points whose returned statuses are valid and whose round-trip error is at most 1 px.
4. Fit a partial affine similarity transform with RANSAC and 2 px reprojection threshold. Require at least 15 inliers, 55% inlier fraction, inlier hull width/height of at least 20% of the image, and fitted scale between 0.95 and 1.05.
5. Evaluate the transform at image centre and publish its displacement in `/vo/flow_px` as `Vector3Stamped` (X/Y are pixels; Z is unused).

The output represents apparent terrain displacement from one accepted image pair. A pair gap above 0.25 s or image-size change resets the reference. Any failed pair marks tracking false; after an active segment this resets the diagnostic odometry origin and increments its frame suffix.

### Optional metric visual odometry

If `height_agl_m > 0`, the node sets

\[
f_x=\frac{W}{2\tan(\mathrm{HFOV}/2)},\qquad s=\frac{h_{AGL}}{f_x}\;\mathrm{m/px},
\]

and integrates the inverse apparent image transform with its similarity scale/angle into a local planar pose. Default `height_agl_m=0`, so launch emits pixel displacement but no metric `/vo/odometry`. This local, fixed-height output is diagnostic and must not be merged across `vo_odom_N` frame resets.

## Terrain survey and matching

In survey mode, `terrain_matching` pairs camera frames with the nearest `/survey/truth` sample within 40 ms. It keeps views only when altitude above the first truth sample is at least 15 m, attitude is near level (`R(2,2) >= 0.96`), and the new view is sufficiently separated from prior views. It stores each qualifying 640 × 480 grayscale image plus position and quaternion in `index.txt`.

In test mode, each view and query gets up to 900 ORB features. A brute-force Hamming matcher applies a 0.75 ratio test. At least 18 tentative correspondences are required before homography estimation with RANSAC (3 px threshold, 800 iterations, 0.995 confidence). The match must have at least 15 inliers and 55% inlier fraction; the inlier hull must cover at least 12,000 px² and contain the query image centre. The projected centre must be in image bounds and its local projected area must be within the code's configured limits. Among passing views, a near-score candidate more than 8 m away causes rejection as ambiguous. Otherwise the stored view pose and projected centre are converted to the `/terrain/centre` map point.

This map match is a candidate horizontal position observation. It depends on repeated texture, suitable view geometry, map survey synchronization and the flat-ground projection. It has not been experimentally validated in this repository.

## Fusion of flow and terrain observations

The fusion node buffers measurements by simulation timestamp and delays processing by 0.5 s to allow late-arriving observations. Measurements older than the already-processed time are dropped. Flow is used only after successful initialization, fresh IMU/pressure, estimated altitude above 5 m, a frame interval between 25 and 75 ms, and a small attitude change. It converts the two camera rays into ground offsets at previous/current attitudes and heights, divides the difference by time, and updates east/north velocity with variance 2.25.

Terrain fixes are accepted only under the same validity gate and when `frame_id` equals `map`. The observed aircraft XY is obtained by subtracting the current projected camera ground offset from the matched ground point; the XY position filter update uses variance 9.0. Both update types use the filter innovation gate above.

## Ground truth and evaluation

`truth_reader` copies the named aircraft pose from Gazebo's dynamic pose message into `PoseStamped`. `evaluation.cpp` retains up to five seconds of truth and linearly interpolates XY between bracketing truth poses for each `/nav/odometry` timestamp. It skips truth intervals over 0.1 s and publishes the running root mean square horizontal error:

\[
\mathrm{RMSE}_{xy}(N)=\sqrt{\frac{1}{N}\sum_{i=1}^{N}\left((\hat x_i-x_i)^2+(\hat y_i-y_i)^2\right)}.
\]

All coordinates must refer to a compatible origin and frame for this metric to be meaningful. The source computes and publishes a value; no measured value is provided in the repository.
