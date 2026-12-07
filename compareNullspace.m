%% Nullspace ON vs OFF: build both joint tables in one run, then plot and render.
% Same setup as controlloop.m (q0, goal pose, trajectory, elbow target);
% keep the two in sync if you change one. kE = 65 is ON, kE = 0 is OFF.
% Run the first cell once; the plot and render cells only need the .mat.
addpath(fileparts(mfilename('fullpath')));
mediaDir = fullfile(fileparts(mfilename('fullpath')), "DemoMedia");   % all outputs go here
if ~isfolder(mediaDir), mkdir(mediaDir); end

kE_on  = 65;
kE_off = 0;
sphereCenter = [0.15, .125, .55];
sphereRadius = .08;
refsFile = fullfile(mediaDir, "nullspace_refs.mat");

[fkFun, JFun, fkElbow, JacElbow] = frankaArmKinematics();
fk = @(q) full(fkFun(q));

q0 = [-0.098609291839854
       0.053170625935523
       0.099441022760159
      -2.382335373397412
      -0.008704440672958
       2.434990214254690
       0.007532265478132];
T0 = fk(q0);

Tf = T0;
Tf(1:3,4)   = T0(1:3,4) + [0; .5; -0];
Tf(1:3,1:3) = axang2rotm([0 0 1 0]) * axang2rotm([1 0 0 pi/2]) * T0(1:3,1:3);

dt   = 1e-3;
Tdur = 6;
[T_ref, V_ref, t] = makePoseTraj(T0, Tf, Tdur, dt);
qNom = q0;
pElbow_ref = [.2; -.1; .4];

ikOn  = buildIKStep(fkFun, JFun, fkElbow, JacElbow, kE_on);
ikOff = buildIKStep(fkFun, JFun, fkElbow, JacElbow, kE_off);
[q_ref_on,  qd_ref_on,  ee_err_on]  = ikJointRefTable(ikOn,  q0, T_ref, V_ref, qNom, dt, pElbow_ref);
[q_ref_off, qd_ref_off, ee_err_off] = ikJointRefTable(ikOff, q0, T_ref, V_ref, qNom, dt, pElbow_ref);
T_ref_on  = T_ref;
T_ref_off = T_ref;

save(refsFile, "q_ref_on", "q_ref_off", "qd_ref_on", "qd_ref_off", ...
    "ee_err_on", "ee_err_off", "T_ref_on", "T_ref_off", "V_ref", "t", "dt", ...
    "q0", "Tf", "pElbow_ref", "kE_on", "kE_off", "sphereCenter", "sphereRadius");
fprintf("saved %s\n", refsFile);

%% EE position tracking plot (green = ON, red = OFF, blue = target)
plotEEError(fk, dt, q_ref_on, T_ref_on, q_ref_off, T_ref_off, saveFile=fullfile(mediaDir, "ee_error_on_off.png"));
% |p - p_ref| only (used in the README)
plotEEError(fk, dt, q_ref_on, T_ref_on, q_ref_off, T_ref_off, saveFile=fullfile(mediaDir, "ee_pos_error.png"), errorOnly=true);

%% Isometric GIFs, 720p at 50 fps (the GIF maximum; use .mp4 for 60)
% load(refsFile)   % to re-render without rerunning the IK
res = [1280 720];          % or [1920 1080] (GIF gets large, see note at the bottom)
common = {"sphereCenter", sphereCenter, "sphereRadius", sphereRadius, "res", res};
saveIKGif(q_ref_on,  T_ref_on,  dt, fullfile(mediaDir, "nullspace_on.gif"),  common{:}, fps=50, label="Nullspace ON");
saveIKGif(q_ref_off, T_ref_off, dt, fullfile(mediaDir, "nullspace_off.gif"), common{:}, fps=50, label="Nullspace OFF");

%% Side (XZ) -> front (YZ) -> top (XY) cycle
views = ["side" "front" "top"];
saveIKGif(q_ref_on,  T_ref_on,  dt, fullfile(mediaDir, "nullspace_on_views.gif"),  common{:}, fps=50, views=views, label="Nullspace ON");
saveIKGif(q_ref_off, T_ref_off, dt, fullfile(mediaDir, "nullspace_off_views.gif"), common{:}, fps=50, views=views, label="Nullspace OFF");

%% Same renders as MP4, 1920x1080 at a true 60 fps (much smaller files than GIF)
mp4 = {"sphereCenter", sphereCenter, "sphereRadius", sphereRadius, "res", [1920 1080], "fps", 60};
saveIKGif(q_ref_on,  T_ref_on,  dt, fullfile(mediaDir, "nullspace_on.mp4"),        mp4{:}, label="Nullspace ON");
saveIKGif(q_ref_off, T_ref_off, dt, fullfile(mediaDir, "nullspace_off.mp4"),       mp4{:}, label="Nullspace OFF");
saveIKGif(q_ref_on,  T_ref_on,  dt, fullfile(mediaDir, "nullspace_on_views.mp4"),  mp4{:}, views=views, label="Nullspace ON");
saveIKGif(q_ref_off, T_ref_off, dt, fullfile(mediaDir, "nullspace_off_views.mp4"), mp4{:}, views=views, label="Nullspace OFF");

% Note on GIF size: with res set there is no size budget. From the size model
% in saveIKGif (~66 KB/frame at 1080p, ~37 KB/frame at 720p), a 6 s run at
% 50 fps is ~11 MB at 720p / ~20 MB at 1080p, and the 3-view cycle is ~3x that.
