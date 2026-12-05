function animateIK(q_ref, T_ref, dt, opts)
% ANIMATEIK  Play back an IK joint table on the Panda/FR3 model.
%   animateIK(q_ref, T_ref, dt)
%   animateIK(q_ref, T_ref, dt, fps=30, gifFile="ik.gif", ...
%             sphereCenter=[0.4 0 0.3], sphereRadius=0.25)
%
%   Draws the reference EE path (dashed), the start/goal frames, and a trail
%   of where the flange actually goes. The trail comes from the Panda model's
%   own FK (panda_link8 = flange), which matches frankaArmKinematics to ~1e-11,
%   so it is an independent check of q_ref, not a replot of T_ref.
%   The meshes are the Panda's; the FR3 has the same kinematics.
    arguments
        q_ref double
        T_ref double
        dt double
        opts.fps double = 30
        opts.gifFile string = ""
        opts.sphereCenter double = []     % [x y z] [m]; empty = no sphere
        opts.sphereRadius double = 0.25
        opts.gifRes double = []           % [w h] px for GIF frames; empty = screen capture
        opts.visible logical = true       % false = render offscreen, no real-time pacing
    end

    robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    qFull = @(q) [q; 0.04; 0.04];          % 7 arm joints + 2 open fingers
    N = size(q_ref, 2);

    fig = figure("Name", "FR3 IK playback", "Color", "w", ...
        "Visible", matlab.lang.OnOffSwitchState(opts.visible), ...
        "InvertHardcopy", "off", "PaperPositionMode", "auto");
    if ~isempty(opts.gifRes)
        % Lay the figure out at half the output size, then print it at 2x DPI:
        % fonts and line widths scale with the pixels instead of going thin.
        fig.Units = "pixels";
        fig.Position(3:4) = opts.gifRes / 2;
    end
    ax  = axes(fig);
    showArm = @(q) show(robot, qFull(q), "Parent", ax, "Visuals", "on", ...
        "Collisions", "off", "Frames", "off", "PreservePlot", false, "FastUpdate", true);
    showArm(q_ref(:,1));
    hold(ax, "on");

    % Reference path and start/goal frames
    pRef = reshape(T_ref(1:3,4,:), 3, []);
    plot3(ax, pRef(1,:), pRef(2,:), pRef(3,:), "k--", "LineWidth", 1.5);
    Tends = T_ref(:,:,[1 end]);
    plotTransforms(tform2trvec(Tends), tform2quat(Tends), ...
        "FrameSize", 0.08, "Parent", ax);

    if ~isempty(opts.sphereCenter)
        s = collisionSphere(opts.sphereRadius);
        s.Pose = trvec2tform(opts.sphereCenter(:).');
        [~, patchObj] = show(s, "Parent", ax);
        patchObj.FaceColor = [0.2 0.6 0.8];
        patchObj.FaceAlpha = 0.5;
        patchObj.EdgeColor = "none";
    end

    trail = animatedline(ax, "Color", [0.85 0.33 0.10], "LineWidth", 2);
    axis(ax, "equal");
    axis(ax, [-0.4 0.9 -0.6 0.6 0 1.1]);
    grid(ax, "on");
    view(ax, 135, 25);
    ax.OuterPosition = [0 0.05 1 0.88];   % margins so the title and axis labels aren't clipped

    % Subsample the 1/dt table down to the playback frame rate
    step = max(1, round(1/(opts.fps*dt)));
    idx  = unique([1:step:N, N]);
    rate = rateControl(opts.fps);
    for i = 1:numel(idx)
        k = idx(i);
        showArm(q_ref(:,k));
        Tee = getTransform(robot, qFull(q_ref(:,k)), "panda_link8");
        addpoints(trail, Tee(1,4), Tee(2,4), Tee(3,4));
        title(ax, sprintf("t = %.2f s", (k-1)*dt));
        drawnow;

        if opts.gifFile ~= ""
            [A, map] = rgb2ind(grabFrame(fig, opts.gifRes), 256);
            if i == 1
                imwrite(A, map, opts.gifFile, "gif", "LoopCount", Inf, "DelayTime", 1/opts.fps);
            else
                imwrite(A, map, opts.gifFile, "gif", "WriteMode", "append", "DelayTime", 1/opts.fps);
            end
        end
        if opts.visible, waitfor(rate); end
    end
    hold(ax, "off");
end

function img = grabFrame(fig, res)
% Screen capture by default; with res = [w h], print the figure offscreen at
% the DPI that makes it exactly w x h (works for invisible figures too).
    if isempty(res)
        img = frame2im(getframe(fig));
        return
    end
    ppi = get(groot, "ScreenPixelsPerInch");
    dpi = round(ppi * res(1) / fig.Position(3));
    img = print(fig, "-RGBImage", sprintf("-r%d", dpi));
    if size(img,1) ~= res(2) || size(img,2) ~= res(1)
        img = imresize(img, [res(2) res(1)]);    % absorb DPI rounding
    end
end
