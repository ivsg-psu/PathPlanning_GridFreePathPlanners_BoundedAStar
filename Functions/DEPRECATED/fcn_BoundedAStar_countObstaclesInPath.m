function varargout = fcn_BoundedAStar_countObstaclesInPath(varargin)
% fcn_BoundedAStar_countObstaclesInPath
% The old name of fcn_PlannerTools_countObstaclesInPath, in the PlannerTools library. It
% warns at its first use and passes everything on, so that older code still works
%
% FORMAT:
%
%      the same as fcn_PlannerTools_countObstaclesInPath
%
% INPUTS:
%
%     (all inputs are passed on to fcn_PlannerTools_countObstaclesInPath)
%
% OUTPUTS:
%
%     (all outputs of fcn_PlannerTools_countObstaclesInPath)
%
% DEPENDENCIES:
%
%     fcn_PlannerTools_countObstaclesInPath (PlannerTools library)
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_planPath, case 20093
%
% This function was written on 2026_12_26 by Sean Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Wrote the code, when the function moved to the PlannerTools library. The
%   % earlier code is in Archive/PlannerHelpers

% TO-DO:
% - Move to Archive after one release

persistent flagHasWarned
if isempty(flagHasWarned)
    warning('BoundedAStar:renamedFunction', ...
        'fcn_BoundedAStar_countObstaclesInPath is now fcn_PlannerTools_countObstaclesInPath, in the PlannerTools library. The old name will be removed after the next release.');
    flagHasWarned = true;
end

varargout = cell(1,max(nargout,1));
[varargout{:}] = fcn_PlannerTools_countObstaclesInPath(varargin{:});

end % Ends fcn_BoundedAStar_countObstaclesInPath
