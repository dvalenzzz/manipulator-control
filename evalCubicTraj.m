function [q, qd, qdd] = evalCubicTraj(traj, t)
% EVALCUBICTRAJ  Evaluate a cubic trajectory built by makeCubicTraj.
%   t may be a scalar or a vector of sample times (e.g. 0:0.02:traj.T).
%   Returns position q and, optionally, velocity qd and acceleration qdd
%   (analytic derivatives -- handy as controller feedforward terms).
%
%   For nJoint joints and nt samples each output is nJoint x nt.
%
%   Times are clamped to [0, T], so sampling past the end HOLDS the final
%   state instead of extrapolating the cubic (which would diverge). If your
%   xdotf is nonzero, "holding" keeps that end velocity -- for a rest-to-rest
%   move set xdotf = 0.

    t = min(max(t(:).', 0), traj.T);          % row vector, clamped to [0,T]

    a = traj.coefs(:,1);  b = traj.coefs(:,2);
    c = traj.coefs(:,3);  d = traj.coefs(:,4);

    q = a + b.*t + c.*t.^2 + d.*t.^3;         % implicit expansion -> nJoint x nt
    if nargout > 1, qd  = b + 2*c.*t + 3*d.*t.^2; end
    if nargout > 2, qdd = 2*c + 6*d.*t;           end
end
