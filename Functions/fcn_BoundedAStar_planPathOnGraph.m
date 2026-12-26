function [cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts, start, finish, polytopes, fig_num, options)
% fcn_BoundedAStar_planPathOnGraph
%
% Finds the cheapest route from a start to a finish on a map of points (x,y),
% when it is known which points can see each other (the visibility graph) and
% what each leg costs (the cost graph). The A* search itself is in the AStar
% library, which knows the points only by their numbers. This function turns
% tables of points into numbers and back, and plots the route.
%
% FORMAT:
%
%    [cost, route] = fcn_BoundedAStar_planPathOnGraph(...
%        vgraph, cgraph, hvec, all_pts, start, finish, polytopes, ...
%        (FigNum=fig_num))
%
% The option FigNum can be left out. The older form still works, with the
% option by position: ..., (fig_num)). It will be removed later.
%
% INPUTS:
%
%    vgraph: the visibility graph as an nxn matrix where n is the number of
%      points (nodes) in the map. A 1 is in position i,j if point j is visible
%      from point i.  0 otherwise.
%
%    cgraph: the cost graph matrix. A cost matrix is an nxn matrix where n is
%      the number of points (nodes) in the map including the start and goal.
%      The value of element i-j is the cost of routing from i to j.
%
%    hvec: the heuristic cost vector. A 1xn vector where n is
%      the number of points (nodes) in the map including the start and goal.
%      The value of element k is the estimated cost of routing from point k to
%      the finish based on a heuristic cost estimation method. The route is the
%      cheapest one only if no estimate is above the real cost still to go.
%
%    all_pts: the point matrix of all points that can be in the route, except
%      the start and finish, where each row is a single point vector
%      (x,y,id,obj_id,isStartEndPt)
%
%    start: the start point vector (x,y,id,obj_id,isStartEndPt)
%
%    finish: the finish point matrix of all valid finishes where each row is a
%      single finish point vector (x,y,id,obj_id,isStartEndPt).
%      The route goes to the one that costs least to reach
%
%    polytopes: the obstacles, used only for the plot. Can be empty ([])
%
%    (optional inputs)
%
%    FigNum: a figure number to plot results. If set to -1, skips any
%      input checking or debugging, no figures will be generated, and sets
%      up code to maximize speed.
%
% OUTPUTS:
%
%    cost: the total cost of the selected route (inf if the finish cannot be
%      reached; the route is then empty)
%
%    route: the waypoints from start to finish.  Each row is a
%      waypoint, and each column is x, y, point ID, polytope/object ID, and a
%      flag indicating if the point is the start/end of the polytope
%
% DEPENDENCIES:
%
%    fcn_AStar_planPath (AStar library, AStar_2026_12_24b or newer)
%    fcn_MapGen_plotPolytopes (MapGen library, only for the plot)
%
%    fcn_VGraph_clearAndBlockedPointsGlobal (VGraph library) makes vgraph, and
%    fcn_BoundedAStar_generateCostGraph makes cgraph and hvec
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_planPathOnGraph
% for a full test suite.
%
% This function was written on spring 2023 by Steve Harnett
% Questions or comments? contact sjharnett@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
%
% As: fcn_BoundedAStar_Astar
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
% As: fcn_BoundedAStar_planPathOnGraph
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from fcn_BoundedAStar_Astar,
%   % so that the name starts with a verb, as the IVSG template asks
% - The figure number can be given by name, FigNum=1 (IVSG template). Older
%   % calls, with the figure number by position, work as before
% - Input checks use MATLAB's own functions, not DebugTools
% - Every plot command is given its axes. All finishes are plotted, not only
%   % the first
%
% TO-DO:
% - (none)

arguments
    vgraph
    cgraph
    hvec
    all_pts
    start
    finish
    polytopes
    fig_num = [] % by position, as in older code
    options.FigNum = [] % by name
end

%% Take each option from the form that was used
if ~isempty(options.FigNum)
    if ~isempty(fig_num)
        error('BoundedAStar:planPathOnGraph:optionGivenTwice','FigNum was given twice, by position and by name.');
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
        % Each table of points must have 5 columns of numbers
        if ~isnumeric(all_pts) || size(all_pts,2)~=5 || any(isnan(all_pts),'all')
            error('BoundedAStar:planPathOnGraph:allPts','The all_pts input must have 5 columns of numbers.');
        end
        if ~isnumeric(start) || size(start,2)~=5 || any(isnan(start),'all')
            error('BoundedAStar:planPathOnGraph:start','The start input must have 5 columns of numbers.');
        end
        if ~isnumeric(finish) || size(finish,2)~=5 || any(isnan(finish),'all')
            error('BoundedAStar:planPathOnGraph:finish','The finish input must have 5 columns of numbers.');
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

% The points in the order of their IDs: row k of this table is point k
pointsTable = [all_pts; start; finish];
startID = start(1,3);
finishIDs = finish(:,3);

% A cost that is not a number would silently close a leg, so stop on it
isLegWithoutCost = (vgraph~=0) & isnan(cgraph);
isLegWithoutCost(1:size(vgraph,1)+1:end) = false; % a point to itself is no leg
if any(isLegWithoutCost,'all')
    [fromID, toID] = find(isLegWithoutCost,1);
    error('BoundedAStar:planPathOnGraph:cgraph','cost to go from node %i to node %i is undefined or nan',fromID,toID);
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
    axesHandle = gca(figure(fig_num)); % the axes in this figure

    % Check to see if hold is already on. If it is not, turn it off again
    % after plotting, so it doesn't affect future plots
    flag_shut_hold_off = ~ishold(axesHandle);
    hold(axesHandle,'on');
    grid(axesHandle,'on');

    % Plot the polytopes
    if ~isempty(polytopes)
        h_plot = fcn_MapGen_plotPolytopes(polytopes,[],[],fig_num);
        set(h_plot, 'HandleVisibility','off')
    end

    % Plot the start and finish points
    plot(axesHandle, start(1), start(2), 'rx', 'MarkerSize', 10, 'LineWidth', 2,'DisplayName','Start')
    plot(axesHandle, finish(:,1), finish(:,2), 'gx', 'MarkerSize', 10, 'LineWidth', 2,'DisplayName','Finish')

    % Plot the path
    if ~isempty(route)
        plot(axesHandle, route(:,1), route(:,2), '-k', 'LineWidth', 2, 'DisplayName', 'Route')
    end

    legend(axesHandle,'Interpreter','none');
    xlabel(axesHandle,'X-East');
    ylabel(axesHandle,'Y-North');
    axis(axesHandle,'equal');

    % Shut the hold off?
    if flag_shut_hold_off
        hold(axesHandle,'off');
    end

end % Ends the flag_do_plot if statement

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
