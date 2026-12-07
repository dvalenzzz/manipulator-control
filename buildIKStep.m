function ikStep = buildIKStep(fkFun, JFun,fkElbow,JacElbow,kE)  
%   IK step function outputted with casadi so it can be called for 
%   any given time interval.   
%
%    The formula for inverse kinematics using damped least squares and null
%    space control is as follows:
%    qd = Jdls (Vref + K e)  +  (I - Jdls J) * kElbow *Jelbow*(pelbowref-pelbow)

%    This lets us control the elbows position (loosely) in the null space
%    of the motion. This motion is 1-dimensional because there is only one
%    redundant degree of freedom.
%   Tuning the gain of the null space elbow motion determines how fast it
%   moves to the desired elbow position pelbowref. 

%   Weights for the poses were chosen based off functionality and should be
%   parametrized for deployment on hardware in the event of unpredictable
%   motion. 
%   kE (optional, default 65) is the elbow nullspace gain. kE = 0 turns the
%   nullspace elbow term off (plain DLS IK), e.g. buildIKStep(..., 0).
    k = 1; % proportional error term
    if nargin < 5 || isempty(kE)
        kE = 65; %gains for elbow motion controls speed of the swing of the elbow.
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

    Jproj = solve(J*J' + 1e-6*SX.eye(6), J)';
    Nproj = SX.eye(7) - Jproj*J;                   % nullspace projector

    % qd = Jdls*(Vref) + Nproj*(bNull*(q0 - q)); %posture control only PINV
    pElbow_ref = SX.sym('pElbow_ref',3);   % elbow target [m] -- must be a Function input below
    Telbow = fkElbow(q);                   
    pElbow = Telbow(1:3,4);
    Je     = JacElbow(q);                  % 3x7
    qd = Jdls*(Vref+k*e) + Nproj*(kE*Je'*(pElbow_ref-pElbow)); % chose gradient method for combining IK task shaping instead of priority.

    ikStep = casadi.Function('ikStep', {q, Tref, Vref, q0, pElbow_ref}, {qd, e}, ...
                      {'q', 'Tref', 'Vref', 'q0', 'pElbow_ref'}, {'qd', 'e'});
end
