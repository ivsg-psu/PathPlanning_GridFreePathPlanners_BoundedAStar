function [cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, all_pts, start, finish, fig_num, options)
% fcn_BoundedAStar_planPathOnGraph3D
%
% Finds the cheapest route from a start to a finish on a map of points with
% three dimensions: x, y and time (or z). It must be known which points can be
% reached from which (the visibility graph) and what each leg costs (the cost
% graph). The A* search itself is in the AStar library, which knows the points
% only by their numbers. This function turns tables of points into numbers and
% back, and plots the route.
%
% FORMAT:
%
%    [cost, route] = fcn_BoundedAStar_planPathOnGraph3D(...
%        vgraph, cgraph, hvec, all_pts, start, finish, ...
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
%      the start and finish, where each row is a single point vector (x,y,t,id)
%
%    start: the start point vector (x,y,t,id)
%
%    finish: the finish point matrix of all valid finishes where each row is a
%      single finish point vector (x,y,t,id). The route goes to the one that
%      costs least to reach
%
%    (optional inputs)
%
%    FigNum: a figure number to plot results. If set to -1, skips any
%      input checking or debugging, no figures will be generated, and sets
%      up code to maximize speed.
%
% OUTPUTS:
%
%    cost: the total cost of the selected route (inf if no finish can be
%      reached; the route is then empty)
%
%    route: the waypoints from start to finish.  Each row is a
%      waypoint, and each column is x, y, t, and point ID
%
% DEPENDENCIES:
%
%    fcn_AStar_planPath (AStar library, AStar_2026_12_24b or newer)
%
%    fcn_VGraph_3dGraphGlobal makes vgraph, and
%    fcn_BoundedAStar_generateCostGraph makes cgraph and hvec
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_planPathOnGraph3D
% for a full test suite.
%
% This function was written on summer 2023 by Steve Harnett
% Questions or comments? contact sjharnett@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
%
% As: fcn_BoundedAStar_Astar3d
% 2023, summer by Steve Harnett
% -- first write of function
% 2023, December by Steve Harnett
% -- remove cost graph generation code and place in fcn_algorithm_generate_cost_graph
% 2025_07_03 by S. Brennan
% -- renamed function to fcn_BoundedAStar_Astar3d from
%    fcn_algorithm_Astar3d
% 2025_07_25 by K. Hayes, kxh1031@psu.edu
% -- fixed formatting and function header details
% 2025_08_18 by K. Hayes
% -- added debug plotting
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B005: MATLAB could not read this file (a missing end)
% - The search now stops when it finds a goal, and also when no goal can be
%   % reached (cost is then inf and the route is empty)
% - Fixed bug B007: with several goals, the cost could belong to a goal other
%   % than the one reached
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B016: the input check refused a phantom goal, whose x, y and t
%   % are NaN
% - Plans with the AStar library's fcn_AStar_planPath. The route is now the
%   % cheapest one also when a leg costs more than the heuristic says, since
%   % the search no longer stops as soon as it sees the finish. With several
%   % finishes it goes to the one that costs least
% - Fixed bug B023: this function read MapGen's switches for input checks and
%   % debugging, not this repo's
% - Internal functions are named as in the IVSG template (fcn_INTERNAL_)
% - The plot formatting is given its axes, so it cannot change another figure
%
% As: fcn_BoundedAStar_planPathOnGraph3D
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from fcn_BoundedAStar_Astar3d,
%   % so that the name starts with a verb, as the IVSG template asks
% - The figure number can be given by name, FigNum=1 (IVSG template). Older
%   % calls, with the figure number by position, work as before
% - Input checks use MATLAB's own functions, not DebugTools
% - Every plot command is given its axes. The start and finishes are plotted
%   % too. The labels no longer name units (they were km and minutes)
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - The header names fcn_VGraph_3dGraphGlobal, where the visibility graph comes
%   % from now

% TO-DO:
% - (none)

arguments
    vgraph
    cgraph
    hvec
    all_pts
    start
    finish
    fig_num = [] % by position, as in older code
    options.FigNum = [] % by name
end

%% Take each option from the form that was used
if ~isempty(options.FigNum)
    if ~isempty(fig_num)
        error('BoundedAStar:planPathOnGraph3D:optionGivenTwice','FigNum was given twice, by position and by name.');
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
        % Each table of points must have 4 columns of numbers
        if ~isnumeric(all_pts) || size(all_pts,2)~=4 || any(isnan(all_pts),'all')
            error('BoundedAStar:planPathOnGraph3D:allPts','The all_pts input must have 4 columns of numbers (x,y,t,id).');
        end
        if ~isnumeric(start) || size(start,2)~=4 || any(isnan(start),'all')
            error('BoundedAStar:planPathOnGraph3D:start','The start input must have 4 columns of numbers (x,y,t,id).');
        end

        % Older code may still add a "phantom goal", one point joined to all
        % real goals, which has NaN for x, y and t. But every goal needs an ID
        if ~isnumeric(finish) || size(finish,2)~=4 || any(isnan(finish(:,4)))
            error('BoundedAStar:planPathOnGraph3D:finish','The finish input must have 4 columns of numbers (x,y,t,id), with an ID in every row.');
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
pointsTable = sortrows([all_pts; start; finish],4);
startID = start(1,4);
finishIDs = finish(:,4);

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
    hold(axesHandle,'on');
    box(axesHandle,'on');

    plot3(axesHandle, start(:,1), start(:,2), start(:,3), 'rx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Start');
    plot3(axesHandle, finish(:,1), finish(:,2), finish(:,3), 'gx', 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Finish');
    if ~isempty(route)
        plot3(axesHandle, route(:,1), route(:,2), route(:,3), '-b', 'LineWidth', 2, 'DisplayName', 'Route');
    end

    xlabel(axesHandle,'x');
    ylabel(axesHandle,'y');
    zlabel(axesHandle,'t');
    view(axesHandle,[36 30]);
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
