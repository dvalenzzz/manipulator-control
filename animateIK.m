function animateIK(q_ref, T_ref, dt, opts)
% ANIMATEIK  Play back an IK joint table on the Panda/FR3 model.
%   animateIK(q_ref, T_ref, dt)
%   animateIK(q_ref, T_ref, dt, fps=30, gifFile="ik.gif", ...
%             sphereCenter=[0.4 0 0.3], sphereRadius=0.25)
%   animateIK(q_ref, T_ref, dt, views=["side" "front" "top"])   % cycle views
%
%   Draws the reference EE path (dashed), the start/goal frames, and a trail
%   of where the flange actually goes. The trail comes from the Panda model's
%   own FK (panda_link8 = flange), which matches frankaArmKinematics to ~1e-11,
%   so it is an independent check of q_ref, not a replot of T_ref.
%   The kinematics are the Panda model's (same as the FR3). The arm links are
%   drawn with the FR3 visual meshes in rsc/meshes/fr3/visual (converted from
%   franka_description's .dae files); the hand and fingers keep the Panda meshes.
%
%   views: the motion plays once per entry, in order. "iso" (az 135, el 25),
%     "side" = XZ plane (looking along +Y), "front" = YZ plane (looking along -X),
%     "top" = XY plane. All views use an orthographic camera.
%   gifFile: a .gif or .mp4 path. GIF frame delays are whole centiseconds and
%     browsers slow down anything under 2 cs, so GIFs top out at 50 fps (higher
%     fps is capped to 50 with a warning). Use .mp4 for a true 60 fps.
    arguments
        q_ref double
        T_ref double
        dt double
        opts.fps double = 30
        opts.gifFile string = ""
        opts.sphereCenter double = []     % [x y z] [m]; empty = no sphere
        opts.sphereRadius double = 0.25
        opts.gifRes double = []           % [w h] px for saved frames; empty = screen capture
        opts.visible logical = true       % false = render offscreen, no real-time pacing
        opts.views string = "iso"         % any of "iso" "side" "front" "top"; several = cycle
        opts.holdTime double = []         % [s] pause on the last frame of each view; [] = 0.75 s when cycling, else 0
        opts.label string = ""            % title prefix, e.g. "Nullspace ON"
    end

    isVideo = endsWith(lower(opts.gifFile), ".mp4");
    fps = opts.fps;
    if opts.gifFile ~= "" && ~isVideo && fps > 50
        warning("animateIK:gifFps", "GIF delays are whole centiseconds; capping %g fps to 50. Use .mp4 for 60 fps.", fps);
        fps = 50;
    end
    holdTime = opts.holdTime;
    if isempty(holdTime), holdTime = 0.75 * (numel(opts.views) > 1); end

    robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    useFR3Meshes(robot);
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
    ax.OuterPosition = [0 0.05 1 0.88];   % margins so the title and axis labels aren't clipped

    % Output writer: GIF frames are appended with imwrite, MP4 goes through VideoWriter
    vw = [];  nOut = 0;
    if isVideo
        vw = VideoWriter(opts.gifFile, "MPEG-4");
        vw.FrameRate = fps;
        vw.Quality = 95;
        open(vw);
        cleanup = onCleanup(@() close(vw));
    end

    % Subsample the 1/dt table down to the playback frame rate
    step = max(1, round(1/(fps*dt)));
    idx  = unique([1:step:N, N]);
    rate = rateControl(fps);
    prefix = "";
    if opts.label ~= "", prefix = opts.label + "  |  "; end
    for v = 1:numel(opts.views)
        viewName = setView(ax, opts.views(v));
        clearpoints(trail);
        for i = 1:numel(idx)
            k = idx(i);
            showArm(q_ref(:,k));
            Tee = getTransform(robot, qFull(q_ref(:,k)), "panda_link8");
            addpoints(trail, Tee(1,4), Tee(2,4), Tee(3,4));
            title(ax, sprintf("%s%s  t = %.2f s", prefix, viewName, (k-1)*dt));
            drawnow;

            last = i == numel(idx);
            if opts.gifFile ~= ""
                emit(grabFrame(fig, opts.gifRes), last * holdTime);
            end
            if opts.visible
                waitfor(rate);
                if last && holdTime > 0, pause(holdTime); end
            end
        end
    end
    hold(ax, "off");

    function emit(img, extraHold)
    % Write one frame; extraHold [s] keeps it on screen longer.
        if isVideo
            for r = 1:1 + round(extraHold * fps)
                writeVideo(vw, img);
            end
        else
            [A, map] = rgb2ind(img, 256);
            delay = 1/fps + extraHold;
            if nOut == 0
                imwrite(A, map, opts.gifFile, "gif", "LoopCount", Inf, "DelayTime", delay);
            else
                imwrite(A, map, opts.gifFile, "gif", "WriteMode", "append", "DelayTime", delay);
            end
        end
        nOut = nOut + 1;
    end
end

function name = setView(ax, v)
% Point the camera at one of the named views and return its title text.
    switch lower(v)
        case "iso"
            view(ax, 135, 25);  camproj(ax, "orthographic"); name = "Isometric";
        case "side"
            view(ax, 0, 0);     camproj(ax, "orthographic"); name = "Side (XZ)";
        case "front"
            view(ax, 90, 0);    camproj(ax, "orthographic"); name = "Front (YZ)";
        case "top"
            view(ax, 0, 90);    camproj(ax, "orthographic"); name = "Top (XY)";
        otherwise
            error("animateIK:view", "Unknown view ""%s"" (use iso, side, front or top).", v);
    end
end

function useFR3Meshes(robot)
% Swap the Panda's coarse link0-link7 visuals for the detailed FR3 meshes.
% Each STL is already in its link's frame, so no extra transform is needed.
    meshDir = fullfile(fileparts(mfilename("fullpath")), "rsc", "meshes", "fr3", "visual");
    for i = 0:7
        name = "panda_link" + i;
        if i == 0
            body = robot.Base;
        else
            body = getBody(robot, name);
        end
        clearVisual(body);
        addVisual(body, "Mesh", fullfile(meshDir, sprintf("link%d.stl", i)));
    end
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
