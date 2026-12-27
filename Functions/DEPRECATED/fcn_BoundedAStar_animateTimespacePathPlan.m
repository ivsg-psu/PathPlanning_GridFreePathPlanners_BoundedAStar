function varargout = fcn_BoundedAStar_animateTimespacePathPlan(varargin)
% fcn_BoundedAStar_animateTimespacePathPlan
% The old name of fcn_Timespace_animatePathPlan, in the
% Timespace library. It warns at its first use and passes everything on, so that
% older code still works
%
% FORMAT:
%
%      the same as fcn_Timespace_animatePathPlan. It stops with an error if there
%      is already a file timespace_animation.gif in the current folder
%
% INPUTS:
%
%     (all inputs are passed on to fcn_Timespace_animatePathPlan)
%
% OUTPUTS:
%
%     (all outputs of fcn_Timespace_animatePathPlan)
%
% DEPENDENCIES:
%
%     fcn_Timespace_animatePathPlan (Timespace library)
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_planPathOnGraph3D, case 20094
%
% This function was written on 2026_12_27 by Sean Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Wrote the code, when the function moved to the Timespace library. The
%   % earlier code is in Archive/Timespace

% TO-DO:
% - Move to Archive after one release

persistent flagHasWarned
if isempty(flagHasWarned)
    warning('BoundedAStar:renamedFunction', ...
        'fcn_BoundedAStar_animateTimespacePathPlan is now fcn_Timespace_animatePathPlan, in the Timespace library. The old name will be removed after the next release.');
    flagHasWarned = true;
end

varargout = cell(1,nargout);
[varargout{:}] = fcn_Timespace_animatePathPlan(varargin{:});

end % Ends fcn_BoundedAStar_animateTimespacePathPlan
