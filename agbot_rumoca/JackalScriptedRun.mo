// Scripted test of JackalSkidSteer (no keyboard): drive 3 s, spin in place
// left for ~pi/2, drive again. Used to check the physics in batch mode:
//   rumoca sim JackalScriptedRun.mo --t-end 10 --solver rk-like --dt 0.004
model JackalScriptedRun
  JackalSkidSteer jackal(
    throttle = if time < 3 then 0.5 else if time < 5 then 0 else 0.5,
    turn = if time > 3.2 and time < 4.4 then 1.0 else 0);
end JackalScriptedRun;
