function varargout = fcn_Visibility_3dGraphGlobal(varargin)
% fcn_Visibility_3dGraphGlobal
% The old name of fcn_VGraph_3dGraphGlobal, in the VGraph library. It
% warns at its first use and passes everything on, so that older code still works
%
% FORMAT:
%
%      vgraph = fcn_Visibility_3dGraphGlobal(...
%          verts, start, finish, all_surfels, speed_limit, ...
%          time_space_polytopes, dt, (figNum))
%
%      This is the old order of the inputs. dt is not used
%
% INPUTS:
%
%     (all inputs are passed on to fcn_VGraph_3dGraphGlobal)
%
% OUTPUTS:
%
%     (all outputs of fcn_VGraph_3dGraphGlobal)
%
% DEPENDENCIES:
%
%     fcn_VGraph_3dGraphGlobal (VGraph library)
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
        'fcn_Visibility_3dGraphGlobal is now fcn_VGraph_3dGraphGlobal, in the VGraph library. The old name will be removed after the next release.');
    flagHasWarned = true;
end

% Old order: ..., time_space_polytopes, dt, (figNum)
figNum = [];
if nargin>7
    figNum = varargin{8};
end
varargout{1} = fcn_VGraph_3dGraphGlobal(varargin{1:6}, FigNum=figNum);

end % Ends fcn_Visibility_3dGraphGlobal
