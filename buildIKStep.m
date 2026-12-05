function ikStep = buildIKStep(fkFun, JFun,fkElbow,JacElbow);  
% resolved-rate IK step as a casadi.Function for real-time use.
%   ikStep = buildIKStep(fkFun, JFun)            % default gains
%   default gains for lambda K and K null are K = 5
%   [qd, e] = ikStep(q, Tref, Vref, qNom)
%     q     7x1  current joints (measured q on the robot)
%     Tref  4x4  reference EE pose at this tick
%     Vref  6x1  feedforward [w_ref; pdot_ref], space frame (rows match JFun)
%     qNom  7x1  posture the nullspace pulls toward (e.g. the ready pose)
%     qd    7x1  joint velocity command
%     e     6x1  pose error from the transform log (Modern Robotics 6.2):
%                  V_b = log(T^-1 * Tref)       body-frame error twist
%                  e   = blkdiag(R,R) * V_b     rotated to JFun's [w_s; pdot]
%                rows. e(1:3) is axis*angle (same as log(Rref*R')); e(4:6)
%                is the EE-origin velocity that follows the error screw.
%
%   qd = J# (Vref + K e)  +  (I - J# J) * kNull (qNom - q)
%   J# = J'(J J' + lambda^2 I)^-1 is the damped pseudo-inverse. The FR3 has
%   7 joints for a 6-D task, so the projector (I - J^+ J) leaves one direction
%   free (elbow self-motion); the posture term only moves the arm along it, so
%   it does not fight the EE task.
    k = 1;
    if nargin<6
    % bNull = 1;       % posture gain [1/s]
    end 
    lambda = 0.05;   % DLS damping coeff
    import casadi.*
    q    = SX.sym('q', 7);
    Tref = SX.sym('Tref', 4, 4);
    Vref = SX.sym('Vref', 6);
    
    q0 = SX.sym('qNom', 7);
    T = fkFun(q);  
    J = JFun(q);
    R = T(1:3,1:3);   p = T(1:3,4);
    Tinv = [R', -R'*p; 0 0 0 1];
    Vb = se3Log(Tinv * Tref);            % error twist in the EE (body) frame
    e  = [R*Vb(1:3); R*Vb(4:6)];         % body -> [w_s; pdot] rows of JFun

    Jdls = solve(J*J' + lambda^2*SX.eye(6), J)';   % = J'(JJ' + l^2 I)^-1 %pinvDLS = J'*(J*J'+lambda^2*eye(6))^-1;

    % Projector gets its own, much smaller damping: with the task's lambda the
    % leak into the task is lambda^2/sigma_min^2 (~25% here), and it showed up
    % as a 5x larger steady pose error. 1e-3 keeps it ~1e-4 and still finite
    % at a singularity.
    Jproj = solve(J*J' + 1e-6*SX.eye(6), J)';
    Nproj = SX.eye(7) - Jproj*J;                   % nullspace projector

    % qd = Jdls*(Vref) + Nproj*(bNull*(q0 - q)); %posture control only PINV
    kE = 10; %gains for elbow motion controls speed of the swing of the elbow.
    pElbow_ref = SX.sym('pElbow_ref',3);   % elbow target [m] -- must be a Function input below
    Telbow = fkElbow(q);                   % casadi.Functions take the full 7x1 q
    pElbow = Telbow(1:3,4);
    Je     = JacElbow(q);                  % 3x7
    qd = Jdls*(Vref+k*e) + Nproj*(kE*Je'*(pElbow_ref-pElbow)); % choose gradient instead of priority.

    ikStep = casadi.Function('ikStep', {q, Tref, Vref, q0, pElbow_ref}, {qd, e}, ...
                      {'q', 'Tref', 'Vref', 'q0', 'pElbow_ref'}, {'qd', 'e'});
end
