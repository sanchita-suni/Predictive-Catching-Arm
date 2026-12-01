function root = project_root(sub)
%PROJECT_ROOT Absolute path of the repository root (or a folder inside it).
%   root = project_root()           -> repo root
%   root = project_root('figures')  -> <repo>/figures, created if missing
%
%   Used by the analysis scripts so figures and media are always written to
%   the same place, whatever MATLAB's current folder is.

    root = fileparts(fileparts(mfilename('fullpath')));
    if nargin >= 1 && ~isempty(sub)
        root = fullfile(root, sub);
        if ~exist(root, 'dir')
            mkdir(root);
        end
    end
end
