function varargout = fcn_Visibility_3dGraphAddPoints(varargin)
% fcn_Visibility_3dGraphAddPoints
% The old name of fcn_VGraph_3dGraphAddPoints, in the VGraph library. It
% warns at its first use and passes everything on, so that older code still works
%
% FORMAT:
%
%      new_vgraph = fcn_Visibility_3dGraphAddPoints(...
%          verts, start, finish, all_surfels, speed_limit, new_pts, ...
%          old_vgraph, (figNum), (time_space_polytopes))
%
%      This is the old order of the inputs. Without time_space_polytopes it
%      stops with an error now, since the graph was not safe then
%
% INPUTS:
%
%     (all inputs are passed on to fcn_VGraph_3dGraphAddPoints)
%
% OUTPUTS:
%
%     (all outputs of fcn_VGraph_3dGraphAddPoints)
%
% DEPENDENCIES:
%
%     fcn_VGraph_3dGraphAddPoints (VGraph library)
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
        'fcn_Visibility_3dGraphAddPoints is now fcn_VGraph_3dGraphAddPoints, in the VGraph library. The old name will be removed after the next release.');
    flagHasWarned = true;
end

% Old order: ..., speed_limit, new_pts, old_vgraph, (figNum), (time_space_polytopes)
figNum = [];
if nargin>7
    figNum = varargin{8};
end
timeSpacePolytopes = [];
if nargin>8
    timeSpacePolytopes = varargin{9};
end
varargout{1} = fcn_VGraph_3dGraphAddPoints(varargin{1:5}, timeSpacePolytopes, varargin{6:7}, FigNum=figNum);

end % Ends fcn_Visibility_3dGraphAddPoints
