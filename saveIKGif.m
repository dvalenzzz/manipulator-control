function saveIKGif(q_ref, T_ref, dt, gifFile, opts)
% SAVEIKGIF  Render an IK playback to a GIF sized to a file-size budget.
%   saveIKGif(q_ref, T_ref, dt)                       % -> ik.gif, ~3 MB
%   saveIKGif(q_ref, T_ref, dt, "elbow_test.gif", targetMB=5)
%   saveIKGif(q_ref, T_ref, dt, "run.gif", res=[1920 1080])   % fixed size, no budget
%   ... sphereCenter=[0.4 0 0.3], sphereRadius=0.25 also pass through.
%
%   Draws the same scene as animateIK in an offscreen figure. With no res
%   given, it picks the largest 16:9 resolution that fits targetMB for this
%   run's length and fps (GIF size ~ frames x pixels^0.7). If that would drop below
%   640x360 it keeps 640x360 and lowers the frame rate instead (min 10 fps).
%   If the file still comes out >15% over budget, it re-renders once using
%   the measured bytes/pixel.
    arguments
        q_ref double
        T_ref double
        dt double
        gifFile string = "ik.gif"
        opts.targetMB double = 3
        opts.fps double = 30
        opts.res double = []              % [w h]; set it to skip the budget
        opts.sphereCenter double = []
        opts.sphereRadius double = 0.25
    end
    % Size model: bytes per frame = c * pixels^0.7. GIF (LZW) size grows slower
    % than pixel count -- smaller frames compress worse. Fit on this scene:
    % 66 KB/frame at 1920x1080, 19 KB/frame at 784x440.
    c   = 2.54;
    dur = (size(q_ref, 2) - 1) * dt;
    budget = opts.targetMB * 1e6;

    if isempty(opts.res)
        [res, fps] = pickRes(budget, dur, opts.fps, c);
    else
        res = opts.res;   fps = opts.fps;
    end
    nF = render(res, fps);

    d = dir(gifFile);
    if isempty(opts.res) && d.bytes > 1.15 * budget
        cMeasured = d.bytes / (nF * prod(res)^0.7);   % refit c on this run
        [res, fps] = pickRes(0.95 * budget, dur, fps, cMeasured);
        nF = render(res, fps);
        d = dir(gifFile);
    end
    fprintf("wrote %s: %d frames @ %d fps, %dx%d, %.2f MB\n", gifFile, nF, ...
        fps, res(1), res(2), d.bytes/1e6);

    function n = render(res, fps)
        animateIK(q_ref, T_ref, dt, fps=fps, gifFile=gifFile, ...
            gifRes=res, visible=false, ...
            sphereCenter=opts.sphereCenter, sphereRadius=opts.sphereRadius);
        close(gcf);
        n = numel(imfinfo(gifFile));
    end
end

function [res, fps] = pickRes(budget, dur, fps, c)
% Largest 16:9 size (multiple of 4 px) with frames * c * pixels^0.7 <= budget.
    nF  = floor(dur * fps) + 1;
    pix = (budget / (nF * c))^(1/0.7);
    h   = min(1080, sqrt(pix * 9/16));
    if h < 360
        h   = 360;
        nFmax = budget / (c * (640*360)^0.7);
        fps = max(10, floor((nFmax - 1) / max(dur, eps)));
    end
    h   = 4 * floor(h / 4);
    res = [4 * round(h * 16/9 / 4), h];
end
