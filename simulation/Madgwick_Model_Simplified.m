
%% MADGWICK FILTER, SIMPLIFIED: a presentation demo (gyro + accelerometer)
% Requires MATLAB R2016b+. No toolboxes. Just press Run.
%
% THE BIG IDEA (say this first)
%   A drone needs to know its tilt. It has two sensors, and each one is flawed:
%     - GYROSCOPE: measures how fast the drone is rotating. Smooth and quick, but it
%       has a tiny bias. Adding up (integrating) rates accumulates that bias, so the
%       estimate DRIFTS away from the truth over time.
%     - ACCELEROMETER: feels gravity, so it knows which way is "down" and never drifts.
%       But it is NOISY, and it would be fooled by shaking.
%   Madgwick fuses them: trust the gyro for fast changes, and let the accelerometer's
%   sense of "down" gently pull the estimate back so errors cannot build up.
%
% ONE MADGWICK UPDATE (repeated 100 times per second)
%   1. Predict: rotate the current estimate using the gyro reading.
%   2. Ask: "given my estimate, which way SHOULD gravity point?"
%   3. Compare that with what the accelerometer actually measured -> the error.
%   4. Find the small rotation that shrinks that error the most (gradient descent).
%   5. Blend:  new estimate = gyro prediction  -  beta * (nudge toward gravity)
%      beta is the only knob: how strongly the accelerometer pulls.
%         tiny beta -> mostly gyro  -> drifts
%         huge beta -> mostly accel -> noisy
%
% HOW TO USE THE FIGURE (suggested reveal order)
%   1. Untick all three estimates: only the TRUE drone (blue) is shown. Press Play.
%   2. Tick "Gyro only": smooth, but it slowly drifts away.
%   3. Tick "Accel only": no drift, but jittery.
%   4. Tick "Madgwick": it starts wrong, snaps onto the truth, and stays smooth.
%   5. Drag the beta slider to show the trade-off live.
%   Click anywhere on a plot to jump to that moment.
%
% LIMITATION (mention at the end)
%   Gravity says nothing about heading (yaw), so this version only corrects roll and
%   pitch. Real drones add a magnetometer for yaw (the "MARG" version of the filter).
 
clear; clc; close all; rng(2);
d2r = @(x) x*pi/180;
 
%% Settings you can change while presenting
T = 20;  fs = 100;  dt = 1/fs;  N = T*fs;  t = (0:N-1)'*dt;
beta0         = 0.1;              % starting beta
gyroBiasDeg   = [1.0 -0.8 0];     % deg/s: the tiny gyro error that causes drift
gyroNoiseDeg  = 0.3;              % deg/s noise
accNoiseG     = 0.03;             % accelerometer noise (in g)
startEstimateWrong = true;        % Madgwick starts level so you can watch it lock on
 
%% 1. The true motion: gentle rolling and pitching
rollDeg  = 5 + 20*sin(2*pi*0.15*t);
pitchDeg = 15*sin(2*pi*0.10*t + 1);
qT = zeros(N,4);
for k = 1:N, qT(k,:) = eul2q(d2r([rollDeg(k) pitchDeg(k) 0])); end
 
% True angular rate (what a perfect gyro would read)
wTrue = zeros(N,3);
for k = 1:N-1
    dq = qmult(qconj(qT(k,:)), qT(k+1,:));
    if dq(1) < 0, dq = -dq; end
    wTrue(k,:) = 2*dq(2:4)/dt;
end
wTrue(N,:) = wTrue(N-1,:);
 
%% 2. Simulated sensors
gyro = wTrue + d2r(gyroBiasDeg) + d2r(gyroNoiseDeg)*randn(N,3);
acc  = gravBody(qT) + accNoiseG*randn(N,3);      % accelerometer reads "down"
 
%% 3. Three estimates
% (a) Gyro only: start from the truth, then just add up the gyro readings
qG = zeros(N,4);  q = qT(1,:);
for k = 1:N
    q = q + 0.5*qmult(q, [0 gyro(k,:)])*dt;  q = q/norm(q);
    qG(k,:) = q;
end
 
% (b) Accelerometer only: tilt straight from the gravity direction (no yaw info)
rollA  = atan2d(acc(:,2), acc(:,3));
pitchA = atan2d(-acc(:,1), hypot(acc(:,2), acc(:,3)));
qA = zeros(N,4);
for k = 1:N, qA(k,:) = eul2q(d2r([rollA(k) pitchA(k) 0])); end
 
% (c) Madgwick: gyro + accelerometer
q0 = [1 0 0 0];  if ~startEstimateWrong, q0 = qT(1,:); end
QM = replayIMU(q0, gyro, acc, beta0, dt);
 
%% 4. Package for the viewer
eT = quat2eulDeg(qT);  eG = quat2eulDeg(qG);  eM = quat2eulDeg(QM);
S.t = t;  S.dt = dt;  S.beta = beta0;  S.q0 = q0;
S.qT = qT;  S.qG = qG;  S.qA = qA;  S.QM = QM;
S.gyro = gyro;  S.acc = acc;  S.accN = acc ./ sqrt(sum(acc.^2, 2));
S.truE = eT(:,1:2);  S.gyrE = eG(:,1:2);  S.accE = [rollA pitchA];  S.madE = eM(:,1:2);
S.gyrErr = tiltErr(qG, qT);  S.accErr = tiltErr(qA, qT);  S.madErr = tiltErr(QM, qT);
 
idx = t >= 2;
fprintf('Average tilt error after 2 s [deg]:  gyro only %.2f | accel only %.2f | Madgwick %.2f\n', ...
    sqrt(mean(S.gyrErr(idx).^2)), sqrt(mean(S.accErr(idx).^2)), sqrt(mean(S.madErr(idx).^2)));
 
simpleViewer(S);
 
%% ===================== Local functions =====================
 
function q = madgwickIMU(q, g, a, beta, dt)
    % One Madgwick update using gyro g (rad/s) and accelerometer a (any units).
    g = g(:).';  a = a(:)/norm(a);
 
    % STEP 1 - Predict with the gyro: how would q change if only the gyro were right?
    qdotGyro = 0.5*qmult(q, [0 g]);
 
    % STEP 2 - Given the current estimate, where SHOULD "down" point (body frame)?
    q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4);
    down = [2*(q2*q4 - q1*q3); 2*(q1*q2 + q3*q4); 2*(0.5 - q2^2 - q3^2)];
 
    % STEP 3 - Compare with what the accelerometer measured: this is the error.
    f = down - a;
 
    % STEP 4 - Which small rotation of q shrinks that error fastest? (gradient)
    Jm = [-2*q3,  2*q4, -2*q1,  2*q2;
           2*q2,  2*q1,  2*q4,  2*q3;
           0,    -4*q2, -4*q3,  0   ];
    step = (Jm.'*f).';
    nS = norm(step);  if nS > 0, step = step/nS; end   % direction only; beta sets size
 
    % STEP 5 - Blend: gyro prediction minus a beta-sized nudge toward gravity
    qdot = qdotGyro - beta*step;
    q = q + qdot*dt;
    q = q/norm(q);
end
 
function Q = replayIMU(q, G, A, beta, dt)
    n = size(G,1);  Q = zeros(n,4);
    for k = 1:n
        q = madgwickIMU(q, G(k,:), A(k,:), beta, dt);
        Q(k,:) = q;
    end
end
 
function simpleViewer(S)
    t = S.t;  N = numel(t);  fs = 1/S.dt;
    cT = [0.1 0.3 0.9];  cG = [0.1 0.6 0.2];  cA = [0.6 0.2 0.8];  cM = [0.9 0.15 0.15];
    fig = figure('Name','Madgwick filter, simplified','Position',[40 40 1350 780]);
 
    % ---------- Banner ----------
    uicontrol(fig,'Style','text','Units','normalized','Position',[0.03 0.925 0.94 0.065], ...
        'FontSize',13,'FontWeight','bold','HorizontalAlignment','left', ...
        'String',['Madgwick in one sentence: trust the gyro for fast motion, and let the ' ...
                  'accelerometer''s sense of "down" slowly pull the estimate back so errors cannot build up.']);
 
    % ---------- 3D axes ----------
    ax = axes('Parent',fig,'Position',[0.03 0.27 0.46 0.62]);
    hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    set(ax,'XLim',[-0.5 0.5],'YLim',[-0.5 0.5],'ZLim',[-0.4 0.4]);
    xlabel(ax,'X (fwd)'); ylabel(ax,'Y'); zlabel(ax,'Z (up)');
    view(ax,135,25);
    plot3(ax,[0 0.45],[0 0],[0 0],'Color',[.7 .7 .7]);
    plot3(ax,[0 0],[0 0.45],[0 0],'Color',[.7 .7 .7]);
    plot3(ax,[0 0],[0 0],[0 0.35],'Color',[.7 .7 .7]);
    title(ax,{'Blue = true tilt  |  green = gyro only  |  purple = accel only  |  red = Madgwick', ...
              'Black arrows on the red drone: solid = "down" measured by the accelerometer,', ...
              'dashed = where the estimate thinks "down" is. The filter works to align them.'}, ...
              'FontSize',9,'FontWeight','normal');
 
    hgT = buildDrone(ax,cT,1.0,true);
    hgM = buildDrone(ax,cM,0.30,false);
    hgG = buildDrone(ax,cG,0.22,false);
    hgA = buildDrone(ax,cA,0.22,false);
    Lv = 0.32;
    aMeas = line('Parent',hgM,'XData',[0 0],'YData',[0 0],'ZData',[0 0],'Color','k', ...
        'LineWidth',2.5,'Marker','o','MarkerIndices',2,'MarkerFaceColor','k');
    aPred = line('Parent',hgM,'XData',[0 0],'YData',[0 0],'ZData',[0 0],'Color','k', ...
        'LineStyle','--','LineWidth',2.5,'Marker','o','MarkerIndices',2,'MarkerFaceColor','k');
 
    % ---------- Plots ----------
    names = {'Roll (deg)','Pitch (deg)'};  bot = [0.67 0.40 0.13];
    axr = gobjects(3,1);
    for j = 1:3
        axr(j) = axes('Parent',fig,'Position',[0.56 bot(j) 0.41 0.20]);
        hold(axr(j),'on'); grid(axr(j),'on'); xlim(axr(j),[t(1) t(end)]);
    end
    lnA = gobjects(2,1); lnG = gobjects(2,1); lnM = gobjects(2,1); lnT = gobjects(2,1);
    dA = gobjects(2,1);  dG = gobjects(2,1);  dM = gobjects(2,1);  dT = gobjects(2,1);
    cur = gobjects(3,1);
    for r = 1:2
        lnA(r) = plot(axr(r),t,S.accE(:,r),'Color',cA,'LineWidth',0.8);
        lnG(r) = plot(axr(r),t,S.gyrE(:,r),'Color',cG,'LineWidth',1.5);
        lnM(r) = plot(axr(r),t,S.madE(:,r),'Color',cM,'LineWidth',2.5);
        lnT(r) = plot(axr(r),t,S.truE(:,r),'Color',cT,'LineWidth',1.3);
        ylabel(axr(r),names{r});
        ylim(axr(r),padLim([S.truE(:,r); S.accE(:,r); S.gyrE(:,r)]));
        cur(r) = mkCursor(axr(r),t(1));
        dA(r) = plot(axr(r),t(1),S.accE(1,r),'o','MarkerFaceColor',cA,'MarkerEdgeColor',cA);
        dG(r) = plot(axr(r),t(1),S.gyrE(1,r),'o','MarkerFaceColor',cG,'MarkerEdgeColor',cG);
        dM(r) = plot(axr(r),t(1),S.madE(1,r),'o','MarkerFaceColor',cM,'MarkerEdgeColor',cM);
        dT(r) = plot(axr(r),t(1),S.truE(1,r),'o','MarkerFaceColor',cT,'MarkerEdgeColor',cT);
        set(axr(r),'XTickLabel',[]);
    end
    legend(axr(1),[lnT(1) lnM(1) lnG(1) lnA(1)],{'True','Madgwick','Gyro only','Accel only'}, ...
           'Location','northwest','AutoUpdate','off');
    title(axr(1),'Tilt over time: truth vs the three estimates','FontSize',9,'FontWeight','normal');
 
    lnEA = plot(axr(3),t,S.accErr,'Color',cA,'LineWidth',0.8);
    lnEG = plot(axr(3),t,S.gyrErr,'Color',cG,'LineWidth',1.5);
    lnEM = plot(axr(3),t,S.madErr,'Color',cM,'LineWidth',2.5);
    ylabel(axr(3),'Tilt error (deg)');  xlabel(axr(3),'Time (s)');
    ylim(axr(3),[0 1.1*max([S.gyrErr; S.accErr; S.madErr])]);
    cur(3) = mkCursor(axr(3),t(1));
    title(axr(3),'Error: gyro drifts, accel is noisy, Madgwick is neither','FontSize',9,'FontWeight','normal');
 
    for j = 1:3
        set(allchild(axr(j)),'HitTest','off');
        set(axr(j),'ButtonDownFcn',@onClickPlot);
    end
 
    % ---------- Controls ----------
    chkG = uicontrol(fig,'Style','checkbox','String','Gyro only','Value',1,'Units','normalized', ...
        'Position',[0.03 0.225 0.10 0.03],'Callback',@onToggle);
    chkA = uicontrol(fig,'Style','checkbox','String','Accel only','Value',1,'Units','normalized', ...
        'Position',[0.14 0.225 0.10 0.03],'Callback',@onToggle);
    chkM = uicontrol(fig,'Style','checkbox','String','Madgwick','Value',1,'Units','normalized', ...
        'Position',[0.25 0.225 0.10 0.03],'Callback',@onToggle);
    chkV = uicontrol(fig,'Style','checkbox','String','Gravity arrows','Value',1,'Units','normalized', ...
        'Position',[0.36 0.225 0.13 0.03],'Callback',@onToggle);
 
    uicontrol(fig,'Style','text','Units','normalized','HorizontalAlignment','left','FontSize',10, ...
        'Position',[0.03 0.185 0.46 0.03], ...
        'String','Beta (strength of the accelerometer correction):  low = trust gyro,  high = trust accel');
    bsl = uicontrol(fig,'Style','slider','Min',-3,'Max',0,'Value',log10(S.beta),'Units','normalized', ...
        'Position',[0.03 0.155 0.34 0.03],'Callback',@onBeta);
    btx = uicontrol(fig,'Style','text','Units','normalized','FontSize',11,'HorizontalAlignment','left', ...
        'Position',[0.38 0.155 0.11 0.03],'String',sprintf('beta = %.3f',S.beta));
 
    txt = uicontrol(fig,'Style','text','Units','normalized','FontSize',10,'HorizontalAlignment','left', ...
        'Position',[0.03 0.065 0.46 0.08]);
    btn = uicontrol(fig,'Style','pushbutton','String','Play','Units','normalized', ...
        'Position',[0.03 0.02 0.08 0.035],'Callback',@onPlay);
    sld = uicontrol(fig,'Style','slider','Min',1,'Max',N,'Value',1,'SliderStep',[1/(N-1) 0.05], ...
        'Units','normalized','Position',[0.13 0.02 0.84 0.035],'Callback',@onSlide);
 
    idx = t >= 2;
    rmsG = sqrt(mean(S.gyrErr(idx).^2));  rmsA = sqrt(mean(S.accErr(idx).^2));
    rmsM = sqrt(mean(S.madErr(idx).^2));
 
    playing = false;
    onToggle();
    update(1);
 
    function update(i)
        set(hgT,'Matrix',poseMatrix(S.qT(i,:)));
        set(hgM,'Matrix',poseMatrix(S.QM(i,:)));
        set(hgG,'Matrix',poseMatrix(S.qG(i,:)));
        set(hgA,'Matrix',poseMatrix(S.qA(i,:)));
        setVec(aMeas, Lv*S.accN(i,:));
        setVec(aPred, Lv*gravBody(S.QM(i,:)));
        set(cur,'XData',[t(i) t(i)]);
        for r = 1:2
            set(dA(r),'XData',t(i),'YData',S.accE(i,r));
            set(dG(r),'XData',t(i),'YData',S.gyrE(i,r));
            set(dM(r),'XData',t(i),'YData',S.madE(i,r));
            set(dT(r),'XData',t(i),'YData',S.truE(i,r));
        end
        txt.String = { sprintf('t = %.1f s     tilt error now:   gyro %.1f   |   accel %.1f   |   Madgwick %.1f deg', ...
                               t(i), S.gyrErr(i), S.accErr(i), S.madErr(i)), ...
                       sprintf('Average error after 2 s:   gyro %.2f   |   accel %.2f   |   Madgwick %.2f deg', ...
                               rmsG, rmsA, rmsM) };
        sld.Value = i;
        drawnow limitrate;
    end
 
    function setVec(hv,v)
        set(hv,'XData',[0 v(1)],'YData',[0 v(2)],'ZData',[0 v(3)]);
    end
 
    function onToggle(~,~)
        st = {'off','on'};
        set([lnG; dG],'Visible',st{chkG.Value+1});  set(lnEG,'Visible',st{chkG.Value+1});
        set(hgG,'Visible',st{chkG.Value+1});
        set([lnA; dA],'Visible',st{chkA.Value+1});  set(lnEA,'Visible',st{chkA.Value+1});
        set(hgA,'Visible',st{chkA.Value+1});
        set([lnM; dM],'Visible',st{chkM.Value+1});  set(lnEM,'Visible',st{chkM.Value+1});
        set(hgM,'Visible',st{chkM.Value+1});
        set([aMeas aPred],'Visible',st{chkV.Value+1});
    end
 
    function onBeta(~,~)
        S.beta = 10^bsl.Value;
        btx.String = sprintf('beta = %.3f', S.beta);
        S.QM = replayIMU(S.q0, S.gyro, S.acc, S.beta, S.dt);
        eM = quat2eulDeg(S.QM);  S.madE = eM(:,1:2);
        S.madErr = tiltErr(S.QM, S.qT);
        for r = 1:2, set(lnM(r),'YData',S.madE(:,r)); end
        set(lnEM,'YData',S.madErr);
        yl = [0 1.1*max([S.gyrErr; S.accErr; S.madErr])];
        ylim(axr(3),yl);  set(cur(3),'YData',yl);
        rmsM = sqrt(mean(S.madErr(idx).^2));
        update(round(sld.Value));
    end
 
    function onSlide(~,~)
        playing = false; btn.String = 'Play';
        update(round(sld.Value));
    end
 
    function onClickPlot(src,~)
        cp = src.CurrentPoint;
        [~,i] = min(abs(t - cp(1,1)));
        playing = false; btn.String = 'Play';
        update(i);
    end
 
    function onPlay(~,~)
        if playing, playing = false; btn.String = 'Play'; return; end
        playing = true; btn.String = 'Pause';
        i = round(sld.Value);  if i >= N, i = 1; end
        stepN = max(1, round(fs/30));                         % ~30 fps, real time
        while playing && i <= N && isvalid(fig)
            update(i);  i = i + stepN;  pause(1/30);
        end
        if isvalid(fig), playing = false; btn.String = 'Play'; end
    end
end
 
function yl = padLim(y)
    lo = min(y(:));  hi = max(y(:));
    if hi - lo < 1e-9, lo = lo - 1; hi = hi + 1; end
    pad = 0.08*(hi - lo);  yl = [lo - pad, hi + pad];
end
 
function h = mkCursor(axh, t0)
    yl = ylim(axh);  ylim(axh, yl);
    h = line('Parent',axh,'XData',[t0 t0],'YData',yl,'Color','k','LineWidth',1.2);
end
 
function g = gravBody(Q)           % where "down" points in the body frame (N x 3)
    w = Q(:,1); x = Q(:,2); y = Q(:,3); z = Q(:,4);
    g = [2*(x.*z - w.*y), 2*(w.*x + y.*z), 1 - 2*(x.^2 + y.^2)];
end
 
function e = tiltErr(Qa, Qb)       % angle between two "down" directions (deg); ignores yaw
    c = sum(gravBody(Qa).*gravBody(Qb), 2);
    e = acosd(min(max(c,-1),1));
end
 
function e = quat2eulDeg(Q)        % N x 3 [roll pitch yaw] in degrees
    w = Q(:,1); x = Q(:,2); y = Q(:,3); z = Q(:,4);
    e = [atan2d(2*(w.*x + y.*z), 1 - 2*(x.^2 + y.^2)), ...
         asind(max(min(2*(w.*y - z.*x), 1), -1)), ...
         atan2d(2*(w.*z + x.*y), 1 - 2*(y.^2 + z.^2))];
end
 
function q = eul2q(rpy)            % [roll pitch yaw] in rad -> quaternion [w x y z]
    cr = cos(rpy(1)/2); sr = sin(rpy(1)/2);
    cp = cos(rpy(2)/2); sp = sin(rpy(2)/2);
    cy = cos(rpy(3)/2); sy = sin(rpy(3)/2);
    q = [cr*cp*cy + sr*sp*sy, ...
         sr*cp*cy - cr*sp*sy, ...
         cr*sp*cy + sr*cp*sy, ...
         cr*cp*sy - sr*sp*cy];
end
 
function r = qmult(p, q)
    r = [p(1)*q(1) - p(2)*q(2) - p(3)*q(3) - p(4)*q(4), ...
         p(1)*q(2) + p(2)*q(1) + p(3)*q(4) - p(4)*q(3), ...
         p(1)*q(3) - p(2)*q(4) + p(3)*q(1) + p(4)*q(2), ...
         p(1)*q(4) + p(2)*q(3) - p(3)*q(2) + p(4)*q(1)];
end
 
function qc = qconj(q)
    qc = [q(1) -q(2) -q(3) -q(4)];
end
 
function M = poseMatrix(q)
    w = q(1); x = q(2); y = q(3); z = q(4);
    M = eye(4);
    M(1:3,1:3) = [1-2*(y^2+z^2), 2*(x*y-w*z),   2*(x*z+w*y);
                  2*(x*y+w*z),   1-2*(x^2+z^2), 2*(y*z-w*x);
                  2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x^2+y^2)];
end
 
function hg = buildDrone(ax, c, a, showAxes)
    hg = hgtransform('Parent',ax);
    L = 0.25; r = 0.09; th = linspace(0,2*pi,30);
    angs = [45 -45 -135 135];                        % first two = front arms
    for i = 1:4
        p = L*[cosd(angs(i)) sind(angs(i))];
        col = c;  if i <= 2, col = [1 0.55 0]; end
        line('Parent',hg,'XData',[0 p(1)],'YData',[0 p(2)],'ZData',[0 0],'Color',c,'LineWidth',3);
        patch('Parent',hg,'XData',p(1)+r*cos(th),'YData',p(2)+r*sin(th), ...
              'ZData',0.01*ones(size(th)),'FaceColor',col,'FaceAlpha',a,'EdgeColor',col);
    end
    V = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] .* [0.06 0.06 0.02];
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch('Parent',hg,'Vertices',V,'Faces',F,'FaceColor',c,'FaceAlpha',a,'EdgeColor','k');
    if showAxes
        line('Parent',hg,'XData',[0 0.2],'YData',[0 0],'ZData',[0 0],'Color','r','LineWidth',2);
        line('Parent',hg,'XData',[0 0],'YData',[0 0.2],'ZData',[0 0],'Color',[0 0.6 0],'LineWidth',2);
        line('Parent',hg,'XData',[0 0],'YData',[0 0],'ZData',[0 0.2],'Color','b','LineWidth',2);
    end
end
