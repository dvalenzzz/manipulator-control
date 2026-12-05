function w = so3Log(R)
% SO3LOG  Matrix log of a rotation, returned as the 3x1 vector w = axis*angle
%   (i.e. [w] = logm(R), so R = expm(skew(w))). Same math as MatrixLog3 in
%   Modern Robotics, including the theta = pi branch where the usual
%   theta/(2 sin theta) formula divides by zero.
%   Works on doubles and on casadi.SX (branches become if_else), so the same
%   function can go inside a casadi.Function -- same pattern as
%   compute_forward_kinematics in dualArm-wrench.
    if isa(R, 'casadi.SX') || isa(R, 'casadi.MX')
        w = so3LogSym(R);
        return
    end
    c  = max(-1, min(1, (trace(R) - 1)/2));
    th = acos(c);
    v  = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)];
    if th < 1e-9
        w = 0.5 * v;                            % R ~ I: first-order term
    elseif pi - th < 1e-6
        % theta ~ pi: axis from the symmetric part, pick the best-conditioned column
        [~, i] = max(diag(R));
        a = R(:, i);   a(i) = a(i) + 1;
        w = th * a / norm(a);
    else
        w = th / (2*sin(th)) * v;
    end
end

function w = so3LogSym(R)
% Symbolic version: every branch is evaluated, if_else picks the valid one
% (a NaN in the unused branch is masked to 0 by CasADi's if_else).
    import casadi.*
    c  = fmin(fmax((R(1,1) + R(2,2) + R(3,3) - 1)/2, -1), 1);
    th = acos(c);
    v  = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)];
    coef = if_else(th < 1e-6, 0.5 + th^2/12, th/(2*sin(th)));   % th/(2 sin th)
    wGen = coef * v;
    a1 = [R(1,1) + 1; R(2,1); R(3,1)];
    a2 = [R(1,2); R(2,2) + 1; R(3,2)];
    a3 = [R(1,3); R(2,3); R(3,3) + 1];
    a  = if_else(R(1,1) >= R(2,2) & R(1,1) >= R(3,3), a1, ...
         if_else(R(2,2) >= R(3,3), a2, a3));
    wPi = th * a / sqrt(a' * a);
    w   = if_else(pi - th < 1e-6, wPi, wGen);
end
