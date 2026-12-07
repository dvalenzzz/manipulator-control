function fig = plotEEError(fk, dt, q_on, T_on, q_off, T_off, opts)
% PLOTEEERROR  End-effector position tracking, nullspace ON vs OFF.
%   plotEEError(fk, dt, q_ref_on, T_ref_on, q_ref_off, T_ref_off)
%   plotEEError(..., saveFile="ee_error.png")
%
%   fk     : @(q) 4x4 flange pose, e.g. @(q) full(fkFun(q)) from frankaArmKinematics
%   q_*    : 7xN joint tables from ikJointRefTable
%   T_*    : 4x4xN reference poses the tables were built from
%
%   Rows 1-3: x, y, z of the flange vs time. ON = green, OFF = red,
%   targets in blue (ON target dark solid, OFF target light dashed; they
%   are the same path when both runs share T_ref, so they overlap).
%   Row 4: position error |p - p_ref| in mm for ON and OFF.
%   The actual position comes from fk(q), not from the IK's own error output.
    arguments
        fk function_handle
        dt double
        q_on double
        T_on double
        q_off double
        T_off double
        opts.saveFile string = ""         % .png/.pdf/... ; empty = don't save
        opts.visible logical = true
        opts.errorOnly logical = false    % true = only the |p - p_ref| plot
    end

    cOn   = [0.10 0.60 0.20];   % green
    cOff  = [0.85 0.15 0.15];   % red
    cTgtOn  = [0.00 0.25 0.70]; % dark blue
    cTgtOff = [0.45 0.70 1.00]; % light blue

    [pOn,  rOn]  = positions(fk, q_on,  T_on);
    [pOff, rOff] = positions(fk, q_off, T_off);
    tOn  = (0:size(pOn, 2)-1)  * dt;
    tOff = (0:size(pOff, 2)-1) * dt;
    eOn  = 1e3 * vecnorm(pOn  - rOn);    % [mm]
    eOff = 1e3 * vecnorm(pOff - rOff);

    if opts.errorOnly
        fig = figure("Name", "EE position error: nullspace ON vs OFF", "Color", "w", ...
            "Visible", matlab.lang.OnOffSwitchState(opts.visible), ...
            "Position", [100 100 900 400]);
        ax = axes(fig);  hold(ax, "on");  grid(ax, "on");
        plot(ax, tOn,  eOn,  "-", "Color", cOn,  "LineWidth", 1.5, "DisplayName", "Nullspace ON");
        plot(ax, tOff, eOff, "-", "Color", cOff, "LineWidth", 1.5, "DisplayName", "Nullspace OFF");
        ylabel(ax, "|p - p_{ref}| [mm]");
        xlabel(ax, "t [s]");
        title(ax, "End-effector position error: nullspace ON vs OFF");
        legend(ax, "Location", "best");
        printStats(eOn, eOff);
        if opts.saveFile ~= ""
            exportgraphics(fig, opts.saveFile, "Resolution", 200);
        end
        return
    end

    fig = figure("Name", "EE position: nullspace ON vs OFF", "Color", "w", ...
        "Visible", matlab.lang.OnOffSwitchState(opts.visible), ...
        "Position", [100 100 900 900]);
    tl = tiledlayout(fig, 4, 1, "TileSpacing", "compact", "Padding", "compact");
    title(tl, "End-effector position: nullspace ON vs OFF");

    axName = ["x", "y", "z"];
    for a = 1:3
        ax = nexttile(tl);  hold(ax, "on");  grid(ax, "on");
        plot(ax, tOn,  rOn(a,:),  "-",  "Color", cTgtOn,  "LineWidth", 3.0, "DisplayName", "Target (ON)");
        plot(ax, tOff, rOff(a,:), "--", "Color", cTgtOff, "LineWidth", 2.0, "DisplayName", "Target (OFF)");
        plot(ax, tOn,  pOn(a,:),  "-",  "Color", cOn,  "LineWidth", 1.5, "DisplayName", "Nullspace ON");
        plot(ax, tOff, pOff(a,:), "-",  "Color", cOff, "LineWidth", 1.5, "DisplayName", "Nullspace OFF");
        ylabel(ax, axName(a) + " [m]");
        if a == 1   % one legend for the whole layout keeps the x axes aligned
            lg = legend(ax, "Orientation", "horizontal");
            lg.Layout.Tile = "north";
        end
    end

    ax = nexttile(tl);  hold(ax, "on");  grid(ax, "on");
    plot(ax, tOn,  eOn,  "-", "Color", cOn,  "LineWidth", 1.5, "DisplayName", "Nullspace ON");
    plot(ax, tOff, eOff, "-", "Color", cOff, "LineWidth", 1.5, "DisplayName", "Nullspace OFF");
    ylabel(ax, "|p - p_{ref}| [mm]");
    xlabel(ax, "t [s]");

    printStats(eOn, eOff);

    if opts.saveFile ~= ""
        exportgraphics(fig, opts.saveFile, "Resolution", 200);
    end
end

function printStats(eOn, eOff)
    fprintf("EE position error  ON: max %.3f mm, RMS %.3f mm, final %.3f mm\n", ...
        max(eOn),  rms(eOn),  eOn(end));
    fprintf("EE position error OFF: max %.3f mm, RMS %.3f mm, final %.3f mm\n", ...
        max(eOff), rms(eOff), eOff(end));
end

function [p, r] = positions(fk, q, T)
% Flange positions from FK and the matching reference positions, 3xN each.
    N = size(q, 2);
    p = zeros(3, N);
    for k = 1:N
        Tk = fk(q(:,k));
        p(:,k) = Tk(1:3,4);
    end
    r = reshape(T(1:3,4,1:N), 3, N);
end
