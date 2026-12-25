function varargout = fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes(varargin)
% fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
% The old name of fcn_BoundedAStar_planPathThroughPolytopes. It warns at its
% first use and passes everything on, so that older code still works
%
% FORMAT:
%
%      the same as fcn_BoundedAStar_planPathThroughPolytopes
%
% INPUTS:
%
%     (all inputs are passed on to fcn_BoundedAStar_planPathThroughPolytopes)
%
% OUTPUTS:
%
%     (all outputs of fcn_BoundedAStar_planPathThroughPolytopes)
%
% DEPENDENCIES:
%
%     fcn_BoundedAStar_planPathThroughPolytopes
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_planPathThroughPolytopes, case 20091
%
% This function was written on 2026_12_25 by Sean Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Wrote the code, when the function got its new name

% TO-DO:
% - Move to Archive after one release (Sean, 2026-12-25)

persistent flagHasWarned
if isempty(flagHasWarned)
    warning('BoundedAStar:renamedFunction', ...
        'fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes is now called fcn_BoundedAStar_planPathThroughPolytopes. The old name will be removed after the next release.');
    flagHasWarned = true;
end

varargout = cell(1,max(nargout,1));
[varargout{:}] = fcn_BoundedAStar_planPathThroughPolytopes(varargin{:});

end % Ends fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
