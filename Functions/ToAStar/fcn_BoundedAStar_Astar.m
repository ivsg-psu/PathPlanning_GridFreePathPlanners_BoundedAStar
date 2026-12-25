function [cost, route] = fcn_BoundedAStar_Astar(vgraph, cgraph, hvec, all_pts, start, finish, polytopes, varargin)
% fcn_BoundedAStar_Astar
%
% A minimal version of the A* algorithm for graph searching.  Designed to contain minimal subprocesses e.g. visibility graph
%
%
%
% FORMAT:
% [cost, route] = fcn_BoundedAStar_Astar(vgraph, cgraph, hvec, all_pts, start, finish, (fig_num))
%
%
% INPUTS:
%
%   vgraph: the visibility graph as an nxn matrix where n is the number of points (nodes) in the map.
%       A 1 is in position i,j if point j is visible from point i.  0 otherwise.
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
%   all_pts: the (n-2)x3 point matrix of all point that can be in the route, except the start and finish where
%       each row is a single point vector (x,y,id,obj_id,isStartEndPt)
%
%   start: the start point vector (x,y,id,obj_id,isStartEndPt)
%
%   finish: the finish point matrix of all valid finishes where each row is a single finish point vector (x,y,id,obj_id,isStartEndPt).
%       The route goes to the one that costs least to reach
%
%
%    (optional inputs)
%
%    fig_num: a figure number to plot results. If set to -1, skips any
%     input checking or debugging, no figures will be generated, and sets
%     up code to maximize speed. As well, if given, this forces the
%     variable types to be displayed as output and as well makes the input
%     check process verbose
%
% OUTPUTS:
%
%    cost: the total cost of the selected route (inf if the finish cannot be
%    reached; the route is then empty)
%
%    route:the matrix as produced by fcn_BoundedAStar_Astar consisting of waypoints.  Each row is a
%    waypoint, and each column is x, y, point ID, polytope/object ID, and a
%    flag indicating if the point is the start/end of the polytope
%
%
% DEPENDENCIES:
%
%    fcn_DebugTools_checkInputsToFunctions
%    fcn_AStar_planPath (AStar library, AStar_2026_12_24b or newer)
%    fcn_MapGen_plotPolytopes (for the plot)
%
%    also, several functions exist to create visibility matrices and fcn_BoundedAStar_generateCostGraph can create cost matrices (cgraph) and heuristic cost vectors (hvec)
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_Astar
% for a full test suite.
%
% This function was written on spring 2023 by Steve Harnett
% Questions or comments? contact sjharnett@psu.edu

%
% REVISION HISTORY:
%
% 2023, spring by Steve Harnett
% -- first write of function
% 2025_07_25 - K. Hayes, kxh1031@psu.edu
% -- reformatted function 
% -- updated function header info
% -- added input and debug checking
% -- added fig_num optional input 
% 2025_07_31 - K. Hayes
% -- updated inputs to include polytopes for plotting purposes
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B018: the function never ended when the finish cannot be reached.
%   % The cost is then inf and the route is empty
% - Fixed bug B019: the cost of the last leg came from the heuristic, not from
%   % the cost graph
% - Plans with the AStar library's fcn_AStar_planPath. The route is now the
%   % cheapest one also when a leg costs more than the heuristic says, since
%   % the search no longer stops as soon as it sees the finish. With several
%   % finishes it goes to the one that costs least
% - Fixed bug B023: this function read MapGen's switches for input checks and
%   % debugging, not this repo's
% - The header gives this function's right name
%
% TO DO:
%
% -- make sure plotting follows the actual size of the data. Should work
%    for now

%% Debugging and Input checks
% Check if flag_max_speed set. This occurs if the fig_num variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 8; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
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
        narginchk(7,MAX_NARGIN);

        % Check the all_points input, make sure it has 5 columns
        fcn_DebugTools_checkInputsToFunctions(...
            all_pts, '5column_of_numbers');

        % Check the start input, make sure it has 5 columns
        fcn_DebugTools_checkInputsToFunctions(...
            start, '5column_of_numbers');

        % Check the finish input, make sure it has 5 columns
        fcn_DebugTools_checkInputsToFunctions(...
            finish, '5column_of_numbers');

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

    % The points in the order of their IDs: row k of this table is point k
    pointsTable = [all_pts; start; finish];
    startID = start(1,3);
    finishIDs = finish(:,3);

    % A cost that is not a number would silently close a leg, so stop on it
    isLegWithoutCost = (vgraph~=0) & isnan(cgraph);
    isLegWithoutCost(1:size(vgraph,1)+1:end) = false; % a point to itself is no leg
    if any(isLegWithoutCost,'all')
        [fromID, toID] = find(isLegWithoutCost,1);
        error('BoundedAStar:Astar:cgraph','cost to go from node %i to node %i is undefined or nan',fromID,toID);
    end

    % Plan with the AStar library. It knows the points only by their numbers.
    % This function checks its inputs itself, so AStar's checks are skipped (-1)
    [cost, routeIDs] = fcn_AStar_planPath(vgraph, cgraph, hvec, startID, finishIDs, FigNum=-1);

    % From point numbers back to rows of points
    if isempty(routeIDs)
        route = []; % no finish can be reached; the cost is inf
    else
        route = pointsTable(routeIDs,:);
        route(1,:) = start(1,:);
        route(end,:) = finish(find(finishIDs==routeIDs(end),1),:);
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
    % % Prep the figure for plotting
    % temp_h = figure(fig_num);
    % flag_rescale_axis = 0;
    % if isempty(get(temp_h,'Children'))
    %     flag_rescale_axis = 1;
    % end      
    % 
    % % Is this 2D or 3D?
    % dimension_of_points = 2; 
    % 
    % % Find size of plotting domain
    % allPointsBeingPlotted = [route; nan nan nan nan nan];
    % 
    % max_plotValues = max(allPointsBeingPlotted);
    % min_plotValues = min(allPointsBeingPlotted);
    % sizePlot = max(max_plotValues) - min(min_plotValues);
    % nudge = sizePlot*0.006; %#ok<NASGU>
    % 
    % % Find size of plotting domain
    % if flag_rescale_axis
    %     percent_larger = 0.3;
    %     axis_range = max_plotValues - min_plotValues;
    %     if (0==axis_range(1,1))
    %         axis_range(1,1) = 2/percent_larger;
    %     end
    %     if (0==axis_range(1,2))
    %         axis_range(1,2) = 2/percent_larger;
    %     end
    %     if dimension_of_points==3 && (0==axis_range(1,3))
    %         axis_range(1,3) = 2/percent_larger;
    %     end
    % 
    %     % Force the axis to be equal?
    %     if 1==1
    %         min_valuesInPlot = min(min_plotValues);
    %         max_valuesInPlot = max(max_plotValues);
    %     else
    %         min_valuesInPlot = min_plotValues;
    %         max_valuesInPlot = max_plotValues;
    %     end
    % 
    %     % Stretch the axes
    %     stretched_min_vertexValues = min_valuesInPlot - percent_larger.*axis_range;
    %     stretched_max_vertexValues = max_valuesInPlot + percent_larger.*axis_range;
    %     axesTogether = [stretched_min_vertexValues; stretched_max_vertexValues];
    %     newAxis = reshape(axesTogether, 1, []);
    %     axis(newAxis);
    % 
    % end
    % goodAxis = axis;

    % Check to see if hold is already on. If it is not, set a flag to turn it
    % off after this function is over so it doesn't affect future plotting
    flag_shut_hold_off = 0;
    if ~ishold
        flag_shut_hold_off = 1;
        hold on
    end

    hold on;
    grid on;

    %Plot the polytopes
    line_spec = 'b-'; % edge line plotting
    line_width = 2; % linewidth of the edge
    axes_limits = [0 1 0 1]; % x and y axes limits
    axis_style = 'square'; % plot axes style
    h = fcn_MapGen_plotPolytopes(polytopes,[],[],fig_num);
    set(h, 'HandleVisibility','off')

    % Plot the start and end points
    plot(start(1), start(2), 'rx', 'MarkerSize', 10, 'LineWidth', 2,'DisplayName','Start')
    plot(finish(1), finish(2), 'gx', 'MarkerSize', 10, 'LineWidth', 2,'DisplayName','Finish')

    % Plot the path
    if ~isempty(route)
        plot(route(:,1), route(:,2), '-k', 'LineWidth', 2, 'DisplayName', 'Route')
    end

    legend('Interpreter','none');
    xlabel('X-East');
    ylabel('Y-North');

    % axis(goodAxis);
    axis equal;

    % Shut the hold off?
    if flag_shut_hold_off
        hold off;
    end

end % Ends the flag_do_plot if statement

if flag_do_debug
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end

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