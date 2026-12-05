function traj = makeCubicTrajEE(p0, pf, pd0, pdf, T)
% MAKECUBICTRAJEE  Cubic move for an end-effector pose vector.
%   traj = makeCubicTrajEE(p0, pf, pd0, pdf, T)
%     p0, pf  : 3x1 position [x;y;z] or 6x1 pose [x;y;z; eul] (Euler angles,
%               same convention as your x_arm(4:6)).
%     pd0,pdf : boundary velocities. [] or omitted -> zeros (rest-to-rest),
%               scalar -> applied to every component.
%     T       : duration [s]
%
%   Thin wrapper around makeCubicTraj (same coefs convention) that:
%     * accepts casadi.DM straight from f_pee_L / f_pee_R (full() -> double,
%       so traj.coefs stays numeric instead of contaminating refs with DM),
%     * defaults / expands the boundary velocities,
%     * for 6x1 poses, wraps the Euler deltas into [-pi,pi] so the hand
%       takes the short way around instead of swinging ~2*pi.
%
%   Evaluate with evalCubicTraj(traj, t): p_ref is 3xnt or 6xnt, e.g.
%       traj_L = makeCubicTrajEE(x0_l_hand, [1;1;0.5], [], [], 2);
%       [p_ref, pd_ref] = evalCubicTraj(traj_L, 0:0.02:traj_L.T);

    p0 = full(p0(:));                 % full() collapses casadi.DM to double
    pf = full(pf(:));
    n  = numel(p0);
    assert(numel(pf) == n && (n == 3 || n == 6), ...
        'p0 and pf must both be 3x1 or 6x1');

    if nargin < 3 || isempty(pd0), pd0 = 0; end
    if nargin < 4 || isempty(pdf), pdf = 0; end
    if isscalar(pd0), pd0 = pd0*ones(n,1); else, pd0 = full(pd0(:)); end
    if isscalar(pdf), pdf = pdf*ones(n,1); else, pdf = full(pdf(:)); end

    % Orientation part: retarget along the shortest angular path.
    if n == 6
        dAng    = pf(4:6) - p0(4:6);
        pf(4:6) = p0(4:6) + mod(dAng + pi, 2*pi) - pi;
    end

    traj = makeCubicTraj(p0, pf, pd0, pdf, T);
end
