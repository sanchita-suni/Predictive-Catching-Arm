function catching_arm_gui()
%CATCHING_ARM_GUI Interactive MATLAB GUI for the UR5e catching simulation.
%   Launches a window with controls for playback speed, the arm's
%   starting joint configuration, the ball's starting position/velocity,
%   and other pipeline parameters. Click "Run Simulation" to execute the
%   full perception -> prediction -> motion-planning -> execution
%   pipeline and watch it animate.
%
%   Usage: just run    catching_arm_gui
%
%   Note on playback speed: most of each frame's time is actual
%   rendering (robot mesh, workspace sphere, catch plane, trajectory
%   line), not the pause this slider controls. Raising it shrinks that
%   pause toward zero, which helps, but won't make playback fully
%   real-time since rendering cost is roughly constant regardless.
%
%   This is a plain MATLAB figure built with uicontrol — it runs in any
%   MATLAB installation (desktop or Online), no App Designer version or
%   extra toolbox required.

    addpath(fullfile(fileparts(mfilename('fullpath')), 'src'));

    panelH = 800; % extra headroom vs. before, so the top control clears the panel's own title
    fig = figure('Name', 'UR5e Catching Arm — Interactive Simulation', ...
                 'NumberTitle', 'off', 'Color', 'w', ...
                 'Position', [60 20 1260 panelH + 40], 'MenuBar', 'none', 'ToolBar', 'none');

    ax = axes('Parent', fig, 'Units', 'pixels', 'Position', [380 20 860 panelH]);

    panel = uipanel('Parent', fig, 'Title', 'Parameters', 'Units', 'pixels', ...
                     'Position', [10 10 360 panelH], 'FontSize', 10);

    xLabel = 10; xField = 190; labelW = 170;

    % --- Playback speed (y: 730-706) ---
    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 730 labelW 20], ...
              'String', 'Playback speed (x real-time)', 'HorizontalAlignment', 'left');
    speedField = uicontrol(panel, 'Style', 'edit', 'Position', [xField 728 100 24], 'String', '1.0');

    % --- Starting joint configuration (y: 694 down to 538) ---
    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 694 labelW 20], ...
              'String', 'Starting joint config (deg):', 'FontWeight', 'bold', 'HorizontalAlignment', 'left');
    jointLabels = {'J1 base', 'J2 shoulder', 'J3 elbow', 'J4 wrist1', 'J5 wrist2', 'J6 wrist3'};
    jointDefaults = [1.0 -89.7 129.7 -130.0 90.0 -91.0]; % pre-positioned at the expected intercept (see diagnose_feasibility.m)
    jointY = [668 642 616 590 564 538];
    jointFields = gobjects(1, 6);
    for j = 1:6
        uicontrol(panel, 'Style', 'text', 'Position', [xLabel jointY(j) 110 20], ...
                  'String', jointLabels{j}, 'HorizontalAlignment', 'left');
        jointFields(j) = uicontrol(panel, 'Style', 'edit', 'Position', [xLabel+120 jointY(j)-2 80 24], ...
                  'String', num2str(jointDefaults(j)));
    end

    % --- Ball starting position (y: 502 down to 424) ---
    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 502 labelW 20], ...
              'String', 'Ball start position p0 (m):', 'FontWeight', 'bold', 'HorizontalAlignment', 'left');
    p0Labels = {'x0', 'y0', 'z0'}; p0Defaults = [3.0 0.4 1.4];
    p0Y = [476 450 424];
    p0Fields = gobjects(1, 3);
    for k = 1:3
        uicontrol(panel, 'Style', 'text', 'Position', [xLabel p0Y(k) 60 20], 'String', p0Labels{k}, 'HorizontalAlignment', 'left');
        p0Fields(k) = uicontrol(panel, 'Style', 'edit', 'Position', [xLabel+60 p0Y(k)-2 80 24], 'String', num2str(p0Defaults(k)));
    end

    % --- Ball initial velocity (y: 388 down to 310) ---
    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 388 labelW 20], ...
              'String', 'Ball velocity v0 (m/s):', 'FontWeight', 'bold', 'HorizontalAlignment', 'left');
    v0Labels = {'vx', 'vy', 'vz'}; v0Defaults = [-2.5 -0.25 4.3];
    v0Y = [362 336 310];
    v0Fields = gobjects(1, 3);
    for k = 1:3
        uicontrol(panel, 'Style', 'text', 'Position', [xLabel v0Y(k) 60 20], 'String', v0Labels{k}, 'HorizontalAlignment', 'left');
        v0Fields(k) = uicontrol(panel, 'Style', 'edit', 'Position', [xLabel+60 v0Y(k)-2 80 24], 'String', num2str(v0Defaults(k)));
    end

    % --- Method and other parameters (y: 274 down to 142) ---
    % 'With fixes' = time-optimal intercept, state-continuous replanning and
    % drag-aware fit; 'Original' = fixed catch plane, rest-to-rest
    % replanning, drag-free fit (see catch_settings.m).
    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 274 labelW 20], ...
              'String', 'Method:', 'FontWeight', 'bold', 'HorizontalAlignment', 'left');
    methodPopup = uicontrol(panel, 'Style', 'popupmenu', 'Position', [xField 274 150 24], ...
              'String', {'With fixes (new)', 'Original (baseline)'}, 'Value', 1);

    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 248 labelW 20], 'String', 'Catch plane X (original only)', 'HorizontalAlignment', 'left');
    catchPlaneField = uicontrol(panel, 'Style', 'edit', 'Position', [xField 246 100 24], 'String', '0.4');

    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 222 labelW 20], 'String', 'Observation noise std (m)', 'HorizontalAlignment', 'left');
    noiseField = uicontrol(panel, 'Style', 'edit', 'Position', [xField 220 100 24], 'String', '0.006');

    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 196 labelW 20], 'String', 'Catch radius (m)', 'HorizontalAlignment', 'left');
    catchRadiusField = uicontrol(panel, 'Style', 'edit', 'Position', [xField 194 100 24], 'String', '0.13');

    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 170 labelW 20], 'String', '# observed samples', 'HorizontalAlignment', 'left');
    nObsField = uicontrol(panel, 'Style', 'edit', 'Position', [xField 168 100 24], 'String', '5');

    % Air drag on the ball. The original method's predictor assumes
    % drag-free flight; the new one also fits the drag coefficient.
    % 0 = drag-free, 0.0194 = tennis-ball-sized sphere.
    uicontrol(panel, 'Style', 'text', 'Position', [xLabel 144 labelW 20], 'String', 'Air drag k (1/m, 0 = none)', 'HorizontalAlignment', 'left');
    dragField = uicontrol(panel, 'Style', 'edit', 'Position', [xField 142 100 24], 'String', '0');

    % --- Run button (y: 100-136) ---
    uicontrol(panel, 'Style', 'pushbutton', 'String', 'Run Simulation', ...
              'Position', [xLabel 100 340 36], 'FontSize', 11, 'FontWeight', 'bold', ...
              'Callback', @onRun);

    % --- Log output (y: 10-92, fixed, well clear of the button above) ---
    logBox = uicontrol(panel, 'Style', 'listbox', 'Position', [xLabel 10 340 82], ...
                        'String', {'Ready. Adjust parameters and click Run Simulation.'}, ...
                        'FontName', 'Consolas', 'FontSize', 9, 'Max', 2, 'Min', 0);

    function onRun(~, ~)
        try
            p = struct();
            methods = {'new', 'baseline'};
            p.method = methods{get(methodPopup, 'Value')};
            p.playbackSpeed = str2double(get(speedField, 'String'));

            readyDeg = zeros(1, 6);
            for jj = 1:6
                readyDeg(jj) = str2double(get(jointFields(jj), 'String'));
            end
            p.readyVals = deg2rad(readyDeg);

            p.p0 = [str2double(get(p0Fields(1), 'String')), ...
                    str2double(get(p0Fields(2), 'String')), ...
                    str2double(get(p0Fields(3), 'String'))];
            p.v0 = [str2double(get(v0Fields(1), 'String')), ...
                    str2double(get(v0Fields(2), 'String')), ...
                    str2double(get(v0Fields(3), 'String'))];

            p.catchPlaneX = str2double(get(catchPlaneField, 'String'));
            p.noiseStd    = str2double(get(noiseField, 'String'));
            p.catchRadius = str2double(get(catchRadiusField, 'String'));
            p.nObs        = round(str2double(get(nObsField, 'String')));
            p.dragK       = str2double(get(dragField, 'String'));

            allNums = [p.playbackSpeed, p.p0, p.v0, p.catchPlaneX, p.noiseStd, p.catchRadius, p.nObs, p.dragK, readyDeg];
            if any(isnan(allNums))
                error('One or more fields contain an invalid (non-numeric) value.');
            end
            if p.playbackSpeed <= 0
                error('Playback speed must be positive.');
            end
            if p.dragK < 0
                error('Air drag k must be zero or positive.');
            end

            set(logBox, 'String', {'Running simulation...'});
            drawnow;

            lines = run_catch_simulation(p, ax);
            if isvalid(logBox)
                set(logBox, 'String', lines, 'Value', 1);
            end
        catch ME
            if isvalid(logBox)
                set(logBox, 'String', [{'ERROR:'}, {ME.message}]);
            else
                disp(['Simulation error (GUI was closed mid-run): ' ME.message]);
            end
        end
    end
end
