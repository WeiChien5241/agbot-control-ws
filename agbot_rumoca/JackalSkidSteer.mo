// Clearpath Jackal on soil: planar skid-steer dynamics with wheel slip.
//
// What is physics here and what is assumed
// -----------------------------------------
//  * Geometry and masses come from jackal.urdf.xacro (wheelbase, track,
//    wheel radius, 16.523 kg chassis + 4 x 0.477 kg wheels, chassis CoG and
//    yaw inertia). Command limits come from jackal_control/control.yaml
//    (wheel_separation_multiplier 1.5) and the teleop scales.
//  * The ground is flat dirt. Each wheel touches it at one point and gets a
//    friction force that opposes the SLIP velocity of that point (regularized
//    Coulomb friction, the same law the Rumoca Collision library uses), with
//    separate longitudinal / lateral coefficients and a rolling-resistance
//    torque. Skid-steer turning therefore comes out of the model: to turn,
//    the wheels MUST scrub sideways, and that costs motor torque.
//  * Motor torque limit, speed-loop gain, wheel inertia and rolling
//    resistance are NOT published by Clearpath. They were FITTED on
//    2026-12-02 to the Nov 17 corn-field bags (fit/fit_model.py: /cmd_vel
//    replayed through this model vs /odometry/filtered). On bags the fit never
//    saw, speed error fell 0.032 -> 0.012 m/s and yaw-rate error 0.061 -> 0.041
//    rad/s. Soil friction (mu_long, mu_lat) could NOT be identified from that
//    slow driving and stays at dry-loam values.
//
// Frames: x forward, y left, z up (ROS REP-103). psi = yaw, CCW positive.
// Inputs: throttle, turn in [-1, 1] (keyboard / gamepad), turn +1 = left.

model JackalSkidSteer

  // ---------- Geometry (jackal.urdf.xacro) ----------
  parameter Real L = 0.262 "Wheelbase, front-rear axle distance [m]";
  parameter Real B = 0.37559 "Track, left-right wheel distance [m]";
  parameter Real R = 0.098 "Wheel radius [m]";

  // ---------- Mass (jackal.urdf.xacro + what the team bolts on) ----------
  parameter Real m_chassis = 16.523 "Chassis mass without wheels [kg]";
  parameter Real m_wheel = 0.477 "One wheel [kg]";
  parameter Real m_payload = 2.0 "Sensors/mounts added on top (camera, Velodyne, mast) [kg]";
  parameter Real x_payload = -0.125 "Payload CoG, forward of base_link [m] (Velodyne mount = -0.125)";
  parameter Real m = m_chassis + 4*m_wheel + m_payload "Total mass [kg]";
  parameter Real x_cg = (m_chassis*0.012 + m_payload*x_payload)/m "Vehicle CoG forward of base_link [m]";
  parameter Real Iz = 0.4485 + 4*m_wheel*((L/2)^2 + (B/2)^2) + m_payload*(x_payload - x_cg)^2
    "Yaw inertia about the CoG [kg m2]";
  parameter Real g = 9.81;

  // Static wheel loads from the CoG position (flat ground, no pitch).
  parameter Real N_front = m*g*(L/2 + x_cg)/L/2 "Normal load on ONE front wheel [N]";
  parameter Real N_rear = m*g*(L/2 - x_cg)/L/2 "Normal load on ONE rear wheel [N]";

  // ---------- Soil (dry loam defaults; mud ~0.35/0.3, pavement ~0.8/0.7) ----------
  parameter Real mu_long = 0.6 "Longitudinal soil friction coefficient [-]";
  parameter Real mu_lat = 0.5 "Lateral (side-scrub) soil friction coefficient [-]";
  parameter Real c_rr = 0.024 "Rolling resistance coefficient [-] (fitted; guess 0.06 assumed softer soil)";
  parameter Real v_eps = 0.05 "Friction regularization speed [m/s]";

  // ---------- Drivetrain (fitted to Nov 17 field data, fit/README.md) ----------
  parameter Real tau_max = 4.7 "Peak torque at ONE wheel [N m] (fitted; guess was 4.0)";
  parameter Real J_wheel = 0.37
    "EFFECTIVE wheel inertia [kg m2] (fitted; also absorbs the robot's ~0.1 s response lag, so not the physical inertia)";
  parameter Real K_speed = 2.36 "Wheel speed-loop gain [N m/(rad/s)] (fitted; guess was 2.0)";
  parameter Real sep_mult = 1.5 "control.yaml wheel_separation_multiplier";

  // ---------- Command mapping ----------
  parameter Real v_max = 1.0 "Forward speed at full stick [m/s] (Jackal limit 2.0)";
  parameter Real w_max = 1.4 "Turn rate at full stick [rad/s] (teleop scale_angular)";
  parameter Real tau_cmd = 0.15 "Stick smoothing time constant [s]";

  // ---------- Inputs ----------
  input Real throttle(start = 0) "Forward stick [-1..1]";
  input Real turn(start = 0) "Turn stick [-1..1], +1 = left";

  // ---------- States ----------
  Real x(start = 0) "World X [m]";
  Real y(start = 0) "World Y [m]";
  Real psi(start = 0) "Yaw [rad]";
  Real vx(start = 0) "Body forward speed [m/s]";
  Real vy(start = 0) "Body lateral speed (sideslip) [m/s]";
  Real r(start = 0) "Yaw rate [rad/s]";
  Real wL(start = 0) "Left wheels spin rate [rad/s]";
  Real wR(start = 0) "Right wheels spin rate [rad/s]";
  Real v_cmd(start = 0) "Smoothed forward command [m/s]";
  Real w_cmd(start = 0) "Smoothed turn command [rad/s]";
  Real thL(start = 0) "Left wheel angle, for the 3D view [rad]";
  Real thR(start = 0) "Right wheel angle, for the 3D view [rad]";

  // ---------- Per-wheel contact (fl, fr, rl, rr) ----------
  Real sx_fl, sx_fr, sx_rl, sx_rr "Longitudinal slip velocity [m/s]";
  Real sy_fl, sy_fr, sy_rl, sy_rr "Lateral slip velocity [m/s]";
  Real Fx_fl, Fx_fr, Fx_rl, Fx_rr "Ground force on body, forward [N]";
  Real Fy_fl, Fy_fr, Fy_rl, Fy_rr "Ground force on body, left [N]";

  // ---------- Motors ----------
  Real wL_ref "Left wheel speed command [rad/s]";
  Real wR_ref "Right wheel speed command [rad/s]";
  Real tauL "Torque at ONE left wheel [N m]";
  Real tauR "Torque at ONE right wheel [N m]";

  // ---------- Readouts for the HUD / the mechanical team ----------
  output Real speed "Ground speed [m/s]";
  output Real slip_pct "Longitudinal slip, % of wheel surface speed";
  output Real torque_pct "Worst wheel torque as % of tau_max (100 = motors saturated)";
  output Real power_W "Mechanical power delivered by all 4 motors [W]";
  output Real tip_margin_pct "Static CoG margin to the nearest axle, % of half-wheelbase (0 = tips)";
  output Real total_mass "Total mass [kg]";

  // Rumoca's viewer maps FLU to Three.js with (-y, z, x), which is a MIRROR
  // (determinant -1): fed y and psi directly, every left turn is drawn as a
  // right turn. (Their rover example hides this by binding the Left key to
  // steering = -1.) The physics above stays REP-103 so it can be compared with
  // real ROS bags; only the viewer gets these mirrored copies, which makes its
  // mapping (y, z, x) -- a proper rotation.
  output Real y_draw "= -y, for the viewer frame only";
  output Real psi_draw "= -psi, for the viewer frame only";

protected
  // Contact points relative to the CoG.
  parameter Real xf = L/2 - x_cg;
  parameter Real xr = -L/2 - x_cg;
  parameter Real yl = B/2;
  parameter Real yr = -B/2;

equation
  // Stick -> smoothed body-velocity command (keyboard steps are not physical).
  tau_cmd*der(v_cmd) = throttle*v_max - v_cmd;
  tau_cmd*der(w_cmd) = turn*w_max - w_cmd;

  // Differential-drive controller, exactly what jackal_control does.
  wL_ref = (v_cmd - w_cmd*sep_mult*B/2)/R;
  wR_ref = (v_cmd + w_cmd*sep_mult*B/2)/R;

  // Speed loop with a SMOOTH torque limit (tanh) so no solver events.
  tauL = tau_max*tanh(K_speed*(wL_ref - wL)/tau_max);
  tauR = tau_max*tanh(K_speed*(wR_ref - wR)/tau_max);

  // Slip velocity of each contact point = point velocity - wheel surface speed.
  sx_fl = vx - r*yl - R*wL;   sy_fl = vy + r*xf;
  sx_rl = vx - r*yl - R*wL;   sy_rl = vy + r*xr;
  sx_fr = vx - r*yr - R*wR;   sy_fr = vy + r*xf;
  sx_rr = vx - r*yr - R*wR;   sy_rr = vy + r*xr;

  // Regularized Coulomb friction with an anisotropic (long/lat) coefficient.
  Fx_fl = -mu_long*N_front*sx_fl/sqrt(sx_fl^2 + sy_fl^2 + v_eps^2);
  Fy_fl = -mu_lat*N_front*sy_fl/sqrt(sx_fl^2 + sy_fl^2 + v_eps^2);
  Fx_fr = -mu_long*N_front*sx_fr/sqrt(sx_fr^2 + sy_fr^2 + v_eps^2);
  Fy_fr = -mu_lat*N_front*sy_fr/sqrt(sx_fr^2 + sy_fr^2 + v_eps^2);
  Fx_rl = -mu_long*N_rear*sx_rl/sqrt(sx_rl^2 + sy_rl^2 + v_eps^2);
  Fy_rl = -mu_lat*N_rear*sy_rl/sqrt(sx_rl^2 + sy_rl^2 + v_eps^2);
  Fx_rr = -mu_long*N_rear*sx_rr/sqrt(sx_rr^2 + sy_rr^2 + v_eps^2);
  Fy_rr = -mu_lat*N_rear*sy_rr/sqrt(sx_rr^2 + sy_rr^2 + v_eps^2);

  // Rigid body in the (rotating) body frame.
  m*(der(vx) - r*vy) = Fx_fl + Fx_fr + Fx_rl + Fx_rr;
  m*(der(vy) + r*vx) = Fy_fl + Fy_fr + Fy_rl + Fy_rr;
  Iz*der(r) = xf*(Fy_fl + Fy_fr) + xr*(Fy_rl + Fy_rr)
            - yl*(Fx_fl + Fx_rl) - yr*(Fx_fr + Fx_rr);

  // Wheels: motor torque minus the ground's reaction minus rolling resistance.
  // Front and rear on one side are driven together, so one state per side.
  2*J_wheel*der(wL) = 2*tauL - R*(Fx_fl + Fx_rl)
                    - c_rr*(N_front + N_rear)*R*tanh(R*wL/v_eps);
  2*J_wheel*der(wR) = 2*tauR - R*(Fx_fr + Fx_rr)
                    - c_rr*(N_front + N_rear)*R*tanh(R*wR/v_eps);
  der(thL) = wL;
  der(thR) = wR;

  // Pose in the world.
  der(x) = vx*cos(psi) - vy*sin(psi);
  der(y) = vx*sin(psi) + vy*cos(psi);
  der(psi) = r;

  // Readouts.
  speed = sqrt(vx^2 + vy^2);
  slip_pct = 100*(R*(wL + wR)/2 - vx)/sqrt((R*(wL + wR)/2)^2 + 0.01);
  torque_pct = 100*noEvent(max(abs(tauL), abs(tauR)))/tau_max;
  power_W = 2*(tauL*wL + tauR*wR);
  tip_margin_pct = 100*(L/2 - abs(x_cg))/(L/2);
  total_mass = m;
  y_draw = -y;
  psi_draw = -psi;

end JackalSkidSteer;
