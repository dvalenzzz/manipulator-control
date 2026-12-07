addpath(fileparts(mfilename('fullpath')));

[fkFun, JFun,fkElbow,JacElbow] = frankaArmKinematics();   
fk = @(q) full(fkFun(q));                
Jf = @(q) full(JFun(q));
ikStep = buildIKStep(fkFun, JFun,fkElbow,JacElbow);       % symbolic function of DLS Jinv 
                                        % for a discrete step is found.
                                        % Takes inputs q Tref Vref q0: joint position, ref transform matrix (desired position and orientation), reference twist, starting joint position.
                                        % outputs desired joint velocity
                                        % and twist error.

% q0 = [0 0 0 -3*pi/4 0 pi/2 pi/4]';
q0 = [-0.098609291839854
0.053170625935523
0.099441022760159
-2.382335373397412
-0.008704440672958
2.434990214254690
0.007532265478132]';
T0 = fk(q0);
J0 = Jf(q0);

%% Goal pose: shift the EE and rotate it (rotations applied in the space frame)
Tf = T0;
Tf(1:3,4)   = T0(1:3,4) + [0; .5; -0];
%% In case you want a rotation too%%
Tf(1:3,1:3) = axang2rotm([0 0 1 0]) * axang2rotm([1 0 0 pi/2]) * T0(1:3,1:3);
% Tf(1:3,1:3) = [1 0 0; 0 -1 0; 0 0 -1];
% Or from Euler angles: Tf(1:3,1:3) = eul2rotm([yaw pitch roll], 'ZYX');

%% Trajectory -> joint reference table
dt   = 1e-3;
Tdur = 6;
[T_ref, V_ref, t] = makePoseTraj(T0, Tf, Tdur, dt);
qNom = q0;                                % nullspace posture target
TE0 = full(fkElbow(q0));
% pElbow_ref = TE0(1:3,4)+[0;-.8;-1];                  % elbow target: where it starts (try + [0;0;0.05])
% pElbow_ref = TE0(1:3,4);                  % elbow target: where it starts (try + [0;0;0.05])
pElbow_ref = [.2;-.1;.4]; %world frame desire elbow position
[q_ref, qd_ref, ee_err] = ikJointRefTable(ikStep, q0, T_ref, V_ref, qNom, dt, pElbow_ref);

fprintf('max |e| %.2e, final |e| %.2e, final FK pos err %.2e m\n', ...
    max(vecnorm(ee_err)), norm(ee_err(:,end)), norm(fk(q_ref(:,end)) * [0;0;0;1] - Tf(:,4)));

%% Play it back on the arm (add gifFile="ik.gif" to save, sphereCenter=[x y z] for a sphere)
animateIK(q_ref, T_ref, dt);

%% Online IK: one step per control tick with the MEASURED joints minimizes error on real hardware where noise and friction is real.
% for k = 1:N
%     q_meas  = ...;                                        % read from robot
%     [qd, e] = ikStep(q_meas, T_ref(:,:,k), V_ref(:,k), qNom);
%     ...send full(qd) (or q_cmd = q_cmd + dt*full(qd)) to the robot
% end
