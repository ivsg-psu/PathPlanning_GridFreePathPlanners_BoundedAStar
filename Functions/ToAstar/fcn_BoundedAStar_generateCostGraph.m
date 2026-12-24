function [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, mode, varargin)
% fcn_BoundedAStar_generateCostGraph
%
% A function for generating a cost matrix and heuristic cost vector.  The
% cost matrix describes the actual cost to go from one point to another in
% a map.  The heuristic vector describes the estimated cost of going from
% each point to the goal.  If there are multiple goals, this is the minimum
% of going to any goal because the heuristic should be an underestimate of
% the actual cost (see:
% http://theory.stanford.edu/~amitp/GameProgramming/Heuristics.html).  Note
% using this function is completely optional.  It is commonly used prior to
% calling a planner such as Astar to conveniently generate a cost map but
% it may be circumvented if the user wishes to generate their own cost
% function and cost function matrix
%
%
% FORMAT:
% [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, mode, (fig_num))
%
%
% INPUTS:
%
%   start: the start point vector as (x,y,id) or (x,y,t,id)
%
%   finish: the finish point matrix of all valid finishes where each row is a single finish point
%     vector as (x,y,id) or (x,y,t,id)
%
%   all_pts: the point matrix of all point that can be in the route, except the start and finish where
%       each row is a single point vector (x,y,t,id)
%
%   mode: a string for how the cost should be expressed. The mode argument must be a string with
%     one of the following values:
%       - "xyz or xyt" - full 3D cost of the Euclidean distance between two points in x,y,z or x,y,t
%       - "time or z only" - cost between two points is only based on their t or z distance
%       - "xy spatial only" - cost between two points is based on their x-y Euclidean distance
%
%   (optional inputs)
% 
%   fig_num: a figure number to plot results. If set to -1, skips any
%   input checking or debugging, no figures will be generated, and sets
%   up code to maximize speed. As well, if given, this forces the
%   variable types to be displayed as output and as well makes the input
%   check process verbose
%
% OUTPUTS:
%
%    cgraph: the cost graph matrix. A cost matrix is an nxn matrix where n is
%      the number of points (nodes) in the map including the start and goal.
%      The value of element i-j is the cost of routing from i to j.
%
%    hvec: the heuristic cost vector. A 1xn vector where n is
%      the number of points (nodes) in the map including the start and goal.
%      The value of element k is the estimated cost of routing from point k to
%      the finish based on a heuristic cost estimation method.
%
%
% DEPENDENCIES:
%
% none
%
% EXAMPLES:
%
% See the script: script_test_3d* and script_test_fcn_algorithm_astar
% for a full test suite.
%
% This function was written on December 2023 by Steve Harnett
% Questions or comments? contact sjharnett@psu.edu
%
% REVISION HISTORY:
%
% December 2023 by Steve Harnett
% -- first write of function
% 2025_07_17 by K. Hayes, kxh1031@psu.edu
% -- copied function to new file from fcn_algorithm_generate_cost_graph to
%    follow library conventions
% 2025_08_06 - K. Hayes
% -- updated fcn header and formatting
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B004: the input check refused points with 4 columns (x,y,t,id),
%   % which this help describes and the 3D planner uses
% - Input checks now use MATLAB's own functions
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B020: a figure number gave an error, since the plot was never
%   % written. It now shows the points, colored by the heuristic cost
%
% TO DO:
%
% -- fill in to-do items here.

%% Debugging and Input checks
% Check if flag_max_speed set. This occurs if the fig_num variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 5; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
    flag_max_speed = 1;
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_MAPGEN_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_MAPGEN_FLAG_CHECK_INPUTS");
    MATLABFLAG_MAPGEN_FLAG_DO_DEBUG = getenv("MATLABFLAG_MAPGEN_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_MAPGEN_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_MAPGEN_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_MAPGEN_FLAG_DO_DEBUG);
        flag_check_inputs  = str2double(MATLABFLAG_MAPGEN_FLAG_CHECK_INPUTS);
    end
end

% flag_do_debug = 1;

if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
    debug_fig_num = 999978; %#ok<NASGU>
else
    debug_fig_num = []; %#ok<NASGU>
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
        % Are there the right number of inputs?
        narginchk(4,MAX_NARGIN);

        % Check the start, finish and all_pts inputs, make sure they are
        % numbers with the same 3 (x,y,id), 4 (x,y,t,id) or 5
        % (x,y,id,obs_id,beg_end) columns
        if ~isnumeric(start) || ~any(size(start,2)==[3 4 5]) || any(isnan(start),'all')
            error('BoundedAStar:generateCostGraph:start','The start input must have 3, 4 or 5 columns of numbers.');
        end
        if ~isnumeric(finish) || size(finish,2)~=size(start,2) || any(isnan(finish),'all')
            error('BoundedAStar:generateCostGraph:finish','The finish input must be numbers, with as many columns as start.');
        end
        if ~isnumeric(all_pts) || size(all_pts,2)~=size(start,2) || any(isnan(all_pts),'all')
            error('BoundedAStar:generateCostGraph:allPts','The all_pts input must be numbers, with as many columns as start.');
        end

    end
end

% Does user want to show the plots?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && (MAX_NARGIN == nargin) 
    temp = varargin{end};
    if ~isempty(temp) % Did the user NOT give an empty figure number?
        fig_num = temp;
        figure(fig_num);
        flag_do_plots = 1;
    end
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

    % make new all pts list including start and end
    all_pts_plus_start_and_fin = [all_pts; start; finish];
    xs = all_pts_plus_start_and_fin(:,1); % vector of all x coords
    ys = all_pts_plus_start_and_fin(:,2); % vector of all y coords

    if mode == "xyz or xyt"
        zs = all_pts_plus_start_and_fin(:,3); % vector of all z coords
        % make cost matrix, called g in A* parlance
        cgraph = sqrt((xs - xs').^2 + (ys - ys').^2 + (zs - zs').^2)'; % distance of every pt from all other pts
        % make heuristic cost vector, called h in A* parlance
        % WARNING h and g must measure the same thing (e.g. the heuristic cannot be time while the actual cost, g, is distance)
        hvec = min(sqrt((xs - finish(:,1)').^2 + (ys - finish(:,2)').^2 + (zs - finish(:,3)').^2),[],2)';
        % xs - finish(:,1)' gives a matrix where each row is a point and each
        % column is a finish point so the element in 3,4 is the difference of
        % point 3 and finish 4
        % then performing min(M,[],2) on this matrix gives a vector with the
        % minimum of each row, i.e. for each point the lowest heuristic cost to
        % a goal.  This is important for the multiple goal case as A* must have
        % a heuristic that underestimtes actual cost
    elseif mode == "time or z only" % same code as above but only accounting for z (or t) distance
        zs = all_pts_plus_start_and_fin(:,3); % vector of all y coords
        cgraph = sqrt((zs - zs').^2)';
        hvec = min(sqrt((zs - finish(:,3)').^2),[],2)';
    elseif mode == "xy spatial only" % same code as above but only accounting for x-y distance
        cgraph = sqrt((xs - xs').^2 + (ys - ys').^2)';
        hvec = min(sqrt((xs - finish(:,1)').^2 + (ys - finish(:,2)').^2),[],2)';
    else
        % if the mode string is not a valid value, throw an error with explanation and suggestion
        error('The mode argument must be a string with the value "xyz or xyt", or "time or z only", "xy spatial only". You may make a cost matrix manually and circumvent using this function by creating as well by making square N-dimensional matrix where N is the numebr of nodes including starts and goals.  Element i-j has a value corresponding to the cost of going form node i to node j.')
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
    % Show every point in the x-y plane, colored by its estimated cost to the
    % nearest finish
    axesHandle = gca(figure(fig_num));
    hold(axesHandle,'on');
    grid(axesHandle,'on');
    scatter(axesHandle, xs, ys, 40, hvec(:), 'filled', 'DisplayName', 'All points');
    plot(axesHandle, start(:,1), start(:,2), 'gx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Start');
    plot(axesHandle, finish(:,1), finish(:,2), 'rx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Finish');
    colorbarHandle = colorbar(axesHandle);
    colorbarHandle.Label.String = 'Estimated cost to the nearest finish';
    legend(axesHandle, 'Location', 'best');
    xlabel(axesHandle, 'X-East');
    ylabel(axesHandle, 'Y-North');
    axis(axesHandle, 'equal');
end % Ends the flag_do_plots if statement

end % end function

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
