function [gap] = fcn_BoundedAStar_findGapOfPoint(point,vertices,fig_num,options)
% fcn_BoundedAStar_findGapOfPoint find which gap the point is in
%
% FORMAT:
%
%    [gap] = fcn_BoundedAStar_findGapOfPoint(...
%        point, vertices, ...
%        FigNum=fig_num)
%
% The options, such as FigNum, can be left out. The older form still works, with
% the options by position: ..., (fig_num)). It will be removed later.
%
% INPUTS:
%
% point: crossing location on the obstacle [x y]
%
% vertices: vertices of the obstacle [x1 y1;...; xn+1 yn+1], where n is the
%   number of vertices in an obstacle
%
% (optional inputs)
%
% fig_num: a figure number to plot results. If set to -1, skips any
% input checking or debugging, no figures will be generated, and sets
% up code to maximize speed. As well, if given, this forces the
% variable types to be displayed as output and as well makes the input
% check process verbose
%
% OUTPUTS:
%
% GAP: the gap the point of interest is between, 
%   ex: gap = 1 means vert1 <= point < vert2
%       gap = 4 means vert4 <= point < vert5
%
% DEPENDENCIES:
%
% fcn_VGraph_calculatePointsOnLines
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_findGapOfPoint
% for a full test suite.
%
% This function was written on 2018_12_21 by Seth Tau
% Questions or comments? sat5340@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
% 2025_07_17 - K. Hayes, kxh1031@psu.edu
% -- copied to new function from
%    fcn_polytope_calculation_point_gap_location to follow library convention
% 2025_08_25 - K. Hayes
% -- updated fcn header and formatting
% -- moved debug plotting into fcn
% 2025_11_06 - S. Brennan, sbrennan@psu.edu
% -- Deprecated fcn_BoundedAStar_calculatePointsOnLines
%    % Changed to: fcn_VGraph_calculatePointsOnLines
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B023: this function read MapGen's switches for input checks and
%   % debugging, not this repo's
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from fcn_BoundedAStar_polytopePointGapLocation,
%   % so that the name starts with a verb, as the IVSG template asks
% - Options can be given by name, such as FigNum=1 (IVSG template). Older calls,
%   % with the options by position, work as before
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Input checks use MATLAB's own functions, not DebugTools
% - Every plot command is given its axes

% TO-DO:
% - (none)

arguments
    point
    vertices
    fig_num = [] % by position, as in older code
    options.FigNum = [] % by name
end

%% Take each option from the form that was used
if ~isempty(options.FigNum)
    if ~isempty(fig_num)
        error('BoundedAStar:findGapOfPoint:optionGivenTwice','FigNum was given twice, by position and by name.');
    end
    fig_num = options.FigNum;
end

%% Debugging and Input checks
% Check if flag_max_speed set. This occurs if the figure number is -1, which
% is not a valid figure number.
flag_max_speed = 0;
if isequal(fig_num,-1)
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
    flag_max_speed = 1;
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS");
    MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG);
        flag_check_inputs  = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS);
    end
end

% flag_do_debug = 1;

if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
end

%% check input arguments?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if 0==flag_max_speed
    if flag_check_inputs
        % Check the point input, make sure it has 2 columns
        if ~isnumeric(point) || size(point,2)~=2 || any(isnan(point),'all')
            error('BoundedAStar:findGapOfPoint:point','The point input must have 2 columns of numbers.');
        end

    end
end

% Does user want to show the plots?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && ~isempty(fig_num) % Did the user give a figure number?
    flag_do_plots = 1;
end

%% Main code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%See: http://patorjk.com/software/taag/#p=display&f=Big&t=Main
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§

% xy-vertices and crossing point
x1 = vertices(1:end-1,1);
y1 = vertices(1:end-1,2);
x2 = vertices(2:end,1);
y2 = vertices(2:end,2);
xi = point(1);
yi = point(2);

% check if the point is on the line between two points
acc = 1e-8;
TF = fcn_VGraph_calculatePointsOnLines(x1,y1,x2,y2,xi,yi,acc); % row vector of 1 or 0 if on lines between (x1,y1) and (x2,y2)
gap = find(TF,1);

% ensure gap is defined
while isempty(gap)
    acc = acc*10; % decrease accuracy to account for changes in variable types
    TF = fcn_VGraph_calculatePointsOnLines(x1,y1,x2,y2,xi,yi,acc); % row vector of 1 or 0 if on lines between (x1,y1) and (x2,y2)
    gap = find(TF,1);
    if acc > 100 % if point too far stop searching
        error('Intersecting point does not appear to be on the line')
    end
end
if acc > 1e-8 % warn if the point is too far away
    warning('Gap assignment may be incorrect, accuracy decreased to %.0e',acc)
end

%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%  

if flag_do_plots
    axesHandle = gca(figure(fig_num)); % the axes in this figure
    hold(axesHandle,'on');
    box(axesHandle,'on');
    plot(axesHandle,vertices(:,1),vertices(:,2),'k-','LineWidth',3, 'DisplayName', 'Polytope')
    plot(axesHandle,point(1),point(2),'gx','LineWidth',3, 'DisplayName', 'Crossing point')
    axis(axesHandle,'square');

end % Ends the flag_do_plots if statement

if flag_do_debug
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end

end % Ends main function

%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§