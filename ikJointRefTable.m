function [q_ref, qd_ref, ee_err] = ikJointRefTable(ikStep, q0, T_ref, V_ref, qNom, dt, varargin)
% IKJOINTREFTABLE  Offline resolved-rate IK: EE pose table -> joint targets.
%   Runs the CasADi step from buildIKStep along a sampled SE(3) trajectory and
%   integrates the commanded qdot, producing a joint-space reference table.
%   Each step is
%       qd = J#(V_ref + K*e) + (I - J+ J) * kNull*(qNom - q)
%   with the transform-based error e = blkdiag(R,R) * log(T^-1 * T_ref).
%   Gains (K, kNull, lambda) live in buildIKStep.
%
%   Inputs:
%     ikStep : casadi.Function from buildIKStep(fkFun, JFun, ...)
%     q0     : 7x1 initial joint positions (table starts here)
%     T_ref  : 4x4xN reference EE poses (e.g. from makePoseTraj)
%     V_ref  : 6xN feedforward [w_ref; pdot_ref], space frame, or [] for zero
%     qNom   : 7x1 posture the nullspace term pulls toward
%     dt     : sample spacing [s]
%     varargin : any extra ikStep inputs after qNom, passed through unchanged
%              each step (e.g. pElbow_ref). Add inputs to ikStep and pass them
%              here without editing this file.
%
%   Outputs:
%     q_ref  : 7xN joint position targets, q_ref(:,k) at t = (k-1)*dt
%     qd_ref : 7xN joint velocity targets (the commanded qdot)
%     ee_err : 6xN pose error [e_w; e_p] at each sample (diagnostic)

    N = size(T_ref, 3);
    if isempty(V_ref), V_ref = zeros(6, N); end

    q      = q0(:);
    q_ref  = zeros(numel(q), N);
    qd_ref = zeros(numel(q), N);
    ee_err = zeros(6, N);
    q_ref(:,1) = q;

    for k = 1:N
        [qd, e] = ikStep(q, T_ref(:,:,k), V_ref(:,k), qNom, varargin{:});
        qd = full(qd);                  % casadi.DM -> double
        ee_err(:,k) = full(e);
        qd_ref(:,k) = qd;

        if k < N
            q = q + dt*qd;
            q_ref(:,k+1) = q;
        end
    end
end
