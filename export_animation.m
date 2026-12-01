function info = export_animation(opts)
%EXPORT_ANIMATION Render the demo video, GIF, poster and before/after video.
%   export_animation()
%   info = export_animation(opts)
%
%   Renders the nominal throw (p0 = [3.0 0.4 1.4] m, v0 = [-2.5 -0.25 4.3]
%   m/s, tennis-ball drag) with every fix on, and writes:
%     media/catch_demo.mp4   1280x720, 30 fps, H.264, half speed with short
%                            holds at each decision
%     media/catch_demo.gif   800 px wide, looping, for the README
%     media/poster.jpg       1600x900 frame at the moment of the catch
%     media/before_after.mp4 the same throw and the same sensor noise,
%                            original method (left) vs new method (right)
%
%   opts (all optional):
%     .noiseSeed  observation-noise seed (default 1, as in main_catching_sim)
%     .dragK      air drag on the ball (default 0.0194, tennis ball)
%     .slow       playback speed factor (default 0.5 = half speed)
%     .outDir     output folder (default <repo>/media)
%
%   The pictures come from prepare_catch_run / simulate_catch, the code the
%   catch-rate study scores. This is ONE throw with ONE noise draw: it
%   illustrates the logic, the catch rate comes from evaluate_catch_rate.
%
%   Requires: Robotics System Toolbox. Uses imresize if the Image
%   Processing Toolbox is installed, otherwise a built-in fallback.

    if nargin < 1, opts = struct(); end
    here = fileparts(mfilename('fullpath'));
    addpath(fullfile(here, 'src'), fullfile(here, 'analysis'));
    use_light_theme();

    noiseSeed = get_opt(opts, 'noiseSeed', 1);
    dragK     = get_opt(opts, 'dragK', 0.0194);
    slow      = get_opt(opts, 'slow', 0.5);
    outDir    = get_opt(opts, 'outDir', project_root('media'));
    if ~exist(outDir, 'dir'), mkdir(outDir); end

    fps = 30;
    W = 1280;  H = 720;            % video size

    % --- Both methods on the same throw and the same noise -----------------
    p = struct('p0', [3.0, 0.4, 1.4], 'v0', [-2.5, -0.25, 4.3], 'dragK', dragK, ...
               'noiseSeed', noiseSeed, 'readyVals', [0, -pi/2, 0, -pi/2, 0, 0]);
    p.method = 'new';
    runNew = prepare_catch_run(p);
    p.method = 'baseline';
    p.ctx = runNew.ctx;
    runOld = prepare_catch_run(p);

    fprintf('Demo throw (noise seed %d, drag k = %.4f 1/m):\n', noiseSeed, dragK);
    print_outcome('  new method     ', runNew.r);
    print_outcome('  original method', runOld.r);
    if ~(runNew.r.caught && runNew.r.contact.caught)
        warning('export_animation:demoMiss', ...
                'The new method misses this throw with this noise seed; the video will show a miss.');
    end

    % ======================================================================
    % 1. catch_demo.mp4 + catch_demo.gif + poster.jpg
    % ======================================================================
    [f, ax] = new_figure(W, H, 1);
    sc = catch_scene_init(ax{1}, runNew, struct('view', [-40 15], 'fontScale', 1.25, ...
         'title', 'UR5e catching a thrown ball: predict, choose the easiest catch, correct mid-flight'));
    ev = sc.ev;

    [tFrames, holdAfter] = timeline({ev}, slow, fps);
    vw = VideoWriter(fullfile(outDir, 'catch_demo.mp4'), 'MPEG-4');
    vw.FrameRate = fps;
    vw.Quality   = 90;
    open(vw);

    gifFile  = fullfile(outDir, 'catch_demo.gif');
    gifEvery = 2;                         % 15 fps GIF
    gifW = 800;  gifH = 450;
    gifMap = [];  nGif = 0;
    posterDone = false;
    tPoster = ev.tEnd + 0.06;             % just after the catch / outcome

    for i = 1:numel(tFrames)
        sc = catch_scene_update(sc, tFrames(i));
        drawnow;
        fr = getframe(f);
        img = fit_size(fr.cdata, H, W);
        nRep = 1 + holdAfter(i);
        for k = 1:nRep
            writeVideo(vw, img);
        end

        if ~posterDone && tFrames(i) >= tPoster
            imwrite(fit_size(fr.cdata, 900, 1600), fullfile(outDir, 'poster.jpg'), 'Quality', 92);
            posterDone = true;
        end

        if mod(i - 1, gifEvery) == 0 || holdAfter(i) > 0
            small = fit_size(fr.cdata, gifH, gifW);
            if isempty(gifMap)
                [ind, gifMap] = rgb2ind(small, 96, 'nodither');
            else
                ind = rgb2ind(small, gifMap, 'nodither');
            end
            delay = gifEvery / fps + holdAfter(i) / fps;
            if nGif == 0
                imwrite(ind, gifMap, gifFile, 'gif', 'LoopCount', Inf, 'DelayTime', delay);
            else
                imwrite(ind, gifMap, gifFile, 'gif', 'WriteMode', 'append', 'DelayTime', delay);
            end
            nGif = nGif + 1;
        end
    end
    close(vw);
    if ~posterDone
        imwrite(fit_size(fr.cdata, 900, 1600), fullfile(outDir, 'poster.jpg'), 'Quality', 92);
    end
    close(f);
    drawnow;

    % ======================================================================
    % 2. before_after.mp4 — original (left) vs new (right)
    % ======================================================================
    [f, ax] = new_figure(W, H, 2);
    scOld = catch_scene_init(ax{1}, runOld, struct('view', [-40 15], 'fontScale', 0.85, ...
            'legend', false, 'title', 'Original: fixed plane, rest-to-rest replanning'));
    scNew = catch_scene_init(ax{2}, runNew, struct('view', [-40 15], 'fontScale', 0.85, ...
            'legend', false, 'title', 'New: time-optimal intercept, continuous replanning'));
    annotation(f, 'textbox', [0 0.94 1 0.06], 'String', ...
               'Same throw, same sensor noise: only the decision-making differs', ...
               'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
               'EdgeColor', 'none', 'FontSize', 14, 'FontWeight', 'bold');

    [tFrames, holdAfter] = timeline({scOld.ev, scNew.ev}, slow, fps);
    vw = VideoWriter(fullfile(outDir, 'before_after.mp4'), 'MPEG-4');
    vw.FrameRate = fps;
    vw.Quality   = 90;
    open(vw);
    for i = 1:numel(tFrames)
        scOld = catch_scene_update(scOld, tFrames(i));
        scNew = catch_scene_update(scNew, tFrames(i));
        drawnow;
        fr = getframe(f);
        img = fit_size(fr.cdata, H, W);
        for k = 1:(1 + holdAfter(i))
            writeVideo(vw, img);
        end
    end
    close(vw);
    close(f);

    % --- Report ---------------------------------------------------------------
    files = {'catch_demo.mp4', 'catch_demo.gif', 'poster.jpg', 'before_after.mp4'};
    info = struct('file', {}, 'MB', {});
    fprintf('Written to %s:\n', outDir);
    for i = 1:numel(files)
        d = dir(fullfile(outDir, files{i}));
        info(i) = struct('file', files{i}, 'MB', d.bytes / 2^20);
        fprintf('  %-18s %6.2f MB\n', files{i}, d.bytes / 2^20);
    end
    fprintf('  GIF frames: %d\n', nGif);
end

% ==========================================================================
function [tFrames, holdAfter] = timeline(evs, slow, fps)
% Frame times at the slowed playback rate, with holds (extra copies of a
% frame) right after each decision so the caption can be read.
    tEnd = 0;
    decisions = [];   outcomes = [];
    for i = 1:numel(evs)
        e = evs{i};
        tEnd = max(tEnd, e.tEnd);
        decisions = [decisions, e.tReact]; %#ok<AGROW>
        if e.corr, decisions = [decisions, e.tCorr]; end %#ok<AGROW>
        outcomes = [outcomes, e.tEnd]; %#ok<AGROW>
    end
    tFrames = (0 : slow / fps : tEnd + 0.5)';
    holdAfter = zeros(size(tFrames));
    holdAfter = add_holds(holdAfter, tFrames, decisions, round(0.9 * fps));
    holdAfter = add_holds(holdAfter, tFrames, outcomes,  round(1.2 * fps));
    holdAfter(end) = holdAfter(end) + round(1.0 * fps);   % rest on the last frame
end

function holdAfter = add_holds(holdAfter, tFrames, times, n)
    for k = unique(times(~isnan(times)))
        j = find(tFrames >= k, 1, 'first');
        if ~isempty(j)
            holdAfter(j) = holdAfter(j) + n;
        end
    end
end

% --------------------------------------------------------------------------
function [f, ax] = new_figure(W, H, nAx)
    f = figure('Color', 'w', 'Units', 'pixels', 'Position', [20 20 W H], ...
               'MenuBar', 'none', 'ToolBar', 'none');
    ax = cell(1, nAx);
    if nAx == 1
        ax{1} = axes('Parent', f, 'Position', [0.03 0.04 0.94 0.86]);
    else
        ax{1} = axes('Parent', f, 'Position', [0.005 0.03 0.49 0.85]);
        ax{2} = axes('Parent', f, 'Position', [0.505 0.03 0.49 0.85]);
    end
end

% --------------------------------------------------------------------------
function img = fit_size(img, h, w)
% Resize a captured frame to exactly h x w (screen scaling makes getframe
% return a slightly different size on different machines).
    if size(img, 1) == h && size(img, 2) == w, return; end
    if exist('imresize', 'file') == 2 && license('test', 'image_toolbox')
        img = imresize(img, [h w], 'bicubic', 'Antialiasing', true);
        return;
    end
    % Fallback: light box blur when shrinking, then bilinear resampling.
    src = im2double(img);
    scale = min(size(img, 1) / h, size(img, 2) / w);
    if scale > 1.2
        k = ones(round(scale)) / round(scale)^2;
        for c = 1:size(src, 3), src(:, :, c) = conv2(src(:, :, c), k, 'same'); end
    end
    [X, Y] = meshgrid(linspace(1, size(src, 2), w), linspace(1, size(src, 1), h));
    out = zeros(h, w, size(src, 3));
    for c = 1:size(src, 3), out(:, :, c) = interp2(src(:, :, c), X, Y, 'linear'); end
    img = im2uint8(out);
end

% --------------------------------------------------------------------------
function print_outcome(label, r)
    reasons = {'unreachable', 'IK failed', 'too slow', 'aim error'};
    if r.caught && r.contact.caught
        fprintf('%s: CAUGHT at t = %.3f s (aim error %.1f mm)\n', label, r.contact.t, 1000 * r.aimErr);
    elseif r.failReason > 0
        fprintf('%s: MISS, %s\n', label, reasons{r.failReason});
    else
        fprintf('%s: MISS, closest approach %.0f mm\n', label, 1000 * r.contact.minDist);
    end
end

% --------------------------------------------------------------------------
function v = get_opt(s, name, default)
    if isfield(s, name) && ~isempty(s.(name))
        v = s.(name);
    else
        v = default;
    end
end
