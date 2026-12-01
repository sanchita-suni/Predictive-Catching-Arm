function use_light_theme()
%USE_LIGHT_THEME Render figures in the light theme for this session only.
%   use_light_theme()
%
%   From R2025a MATLAB can follow the operating system's dark mode. In
%   batch runs (matlab -batch) the figures then render with black axes
%   and grey text even though their properties say otherwise, so saved
%   PNGs and videos come out dark. This sets a TEMPORARY appearance value
%   (cleared when MATLAB exits; the saved preference is not touched).
%   Called by run_all.m and export_animation.m, which write images.
%   Does nothing on releases without the setting.

    try
        s = settings;
        s.matlab.appearance.MATLABTheme.TemporaryValue = 'Light';
    catch
        % Older MATLAB: figures are always light.
    end
end
