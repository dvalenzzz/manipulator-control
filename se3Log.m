function V = se3Log(T)
% SE3LOG  Matrix log of a transform as a 6x1 twist V = [w; v] (axis*angle
%   and linear part), i.e. [V] = logm(T), T = expm([V]). Same as MatrixLog6
%   in Modern Robotics, written with w = omega_hat*theta:
%       v = (I - [w]/2 + c2*[w]^2) * p,   c2 = (1 - (th/2)cot(th/2)) / th^2
%   (that is theta*G^-1(theta)*p). c2 -> 1/12 as th -> 0.
%   Works on doubles and on casadi.SX, like so3Log.
    R = T(1:3,1:3);   p = T(1:3,4);
    w  = so3Log(R);
    W  = [0 -w(3) w(2); w(3) 0 -w(1); -w(2) w(1) 0];
    th = sqrt(w' * w);
    if isa(T, 'casadi.SX') || isa(T, 'casadi.MX')
        c2 = casadi.SX.zeros(1,1) + if_else(th < 1e-3, 1/12 + th^2/720, ...
             (1 - (th/2)*cos(th/2)/sin(th/2)) / th^2);
    elseif th < 1e-3
        c2 = 1/12 + th^2/720;
    else
        c2 = (1 - (th/2)*cot(th/2)) / th^2;
    end
    v = (eye(3) - W/2 + c2*(W*W)) * p;
    V = [w; v];
end
