function varargout = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(varargin)
% fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons
% The old name of fcn_Timespace_makePolyhedraFromPolygons, in the
% Timespace library. It warns at its first use and passes everything on, so that
% older code still works
%
% FORMAT:
%
%      the same as fcn_Timespace_makePolyhedraFromPolygons
%
% INPUTS:
%
%     (all inputs are passed on to fcn_Timespace_makePolyhedraFromPolygons)
%
% OUTPUTS:
%
%     (all outputs of fcn_Timespace_makePolyhedraFromPolygons)
%
% DEPENDENCIES:
%
%     fcn_Timespace_makePolyhedraFromPolygons (Timespace library)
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
        'fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons is now fcn_Timespace_makePolyhedraFromPolygons, in the Timespace library. The old name will be removed after the next release.');
    flagHasWarned = true;
end

varargout = cell(1,max(nargout,1));
[varargout{:}] = fcn_Timespace_makePolyhedraFromPolygons(varargin{:});

end % Ends fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons
