function varargout = fcn_Visibility_3dEdgesThroughObstacles(varargin)
% fcn_Visibility_3dEdgesThroughObstacles
% The old name of fcn_VGraph_3dEdgesThroughObstacles, in the VGraph library. It
% warns at its first use and passes everything on, so that older code still works
%
% FORMAT:
%
%      the same as fcn_VGraph_3dEdgesThroughObstacles
%
% INPUTS:
%
%     (all inputs are passed on to fcn_VGraph_3dEdgesThroughObstacles)
%
% OUTPUTS:
%
%     (all outputs of fcn_VGraph_3dEdgesThroughObstacles)
%
% DEPENDENCIES:
%
%     fcn_VGraph_3dEdgesThroughObstacles (VGraph library)
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_planPathOnGraph3D, case 20093
%
% This function was written on 2026_12_27 by Sean Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Wrote the code, when the function moved to the VGraph library. The
%   % earlier code is in Archive/Visibility3D

% TO-DO:
% - Move to Archive after one release

persistent flagHasWarned
if isempty(flagHasWarned)
    warning('BoundedAStar:renamedFunction', ...
        'fcn_Visibility_3dEdgesThroughObstacles is now fcn_VGraph_3dEdgesThroughObstacles, in the VGraph library. The old name will be removed after the next release.');
    flagHasWarned = true;
end

varargout{1} = fcn_VGraph_3dEdgesThroughObstacles(varargin{:});

end % Ends fcn_Visibility_3dEdgesThroughObstacles
