function [T_ref, V_ref, t] = makePoseTraj(T0, Tf, Tdur, dt)
% MAKEPOSETRAJ  Rest-to-rest SE(3) trajectory with a cubic time scaling.
%   Position moves on a straight line, orientation on the SO(3) geodesic
%   (decoupled Cartesian trajectory, Modern Robotics Ch. 9.2):
%       s(t) = 3(t/T)^2 - 2(t/T)^3
%       p(s) = p0 + s*(pf - p0)
%       R(s) = R0 * expm(s*[r]),   r = log(R0' * Rf)
%   Velocity feedforward, space frame (same rows as JFun: [w; pdot]):
%       w_s  = R0 * r * sdot       (exp(s[r]) r = r, so the axis is fixed)
%       pdot = (pf - p0) * sdot
%
%   Outputs: T_ref 4x4xN, V_ref 6xN, t 1xN  -- ready for ikJointRefTable.
    t  = 0:dt:Tdur;
    N  = numel(t);
    R0 = T0(1:3,1:3);  p0 = T0(1:3,4);
    Rf = Tf(1:3,1:3);  pf = Tf(1:3,4);
    r  = so3Log(R0' * Rf);
    rx = [0 -r(3) r(2); r(3) 0 -r(1); -r(2) r(1) 0];

    T_ref = repmat(eye(4), 1, 1, N);
    V_ref = zeros(6, N);
    for k = 1:N
        tau  = t(k) / Tdur;
        s    = 3*tau^2 - 2*tau^3;
        sdot = (6*tau - 6*tau^2) / Tdur;
        T_ref(1:3,1:3,k) = R0 * expm(s * rx);
        T_ref(1:3,4,k)   = p0 + s*(pf - p0);
        V_ref(:,k)       = [R0*r*sdot; (pf - p0)*sdot];
    end
end
