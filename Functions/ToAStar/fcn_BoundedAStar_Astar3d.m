function [cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, all_pts, start, finish, varargin)
% fcn_BoundedAStar_Astar3d
%
% A minimal version of the A* algorithm for graph searching.  Designed to contain minimal subproceses e.g. visibility graph
% This assumes points are 3D e.g. having an x, y, and z or t dimensions
%
% FORMAT:
% [cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, all_pts, start, finish, (fig_num))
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
%   start: the start point vector (x,y,t,id)
%
%   finish: the finish point matrix of all valid finishes where each row is a single finish point vector (x,y,t,id)
%       The route goes to the one that costs least to reach. A phantom goal
%       (fcn_BoundedAStar_createPhantomGoal, not needed anymore) has NaN for x, y and t
%
%   all_pts: the (n-2)x4 point matrix of all point that can be in the route, except the start and finish where
%       each row is a single point vector (x,y,t,id)
%
%   (optional inputs)
%
%   fig_num: a figure number to plot results. If set to -1, skips any
%     input checking or debugging, no figures will be generated, and sets
%     up code to maximize speed. As well, if given, this forces the
%     variable types to be displayed as output and as well makes the input
%     check process verbose
%
%
% OUTPUTS:
%
%     cost: the total cost of the selected route
%
%    route: the matrix as produced by fcn_BoundedAStar_Astar3d consisting of waypoints.  Each row is a
%    waypoint, and each column is x, y, t, and point ID
%
%
% DEPENDENCIES:
%
% fcn_DebugTools_checkInputsToFunctions
% fcn_AStar_planPath (AStar library, AStar_2026_12_24b or newer)
%
%    also, several functions exist to create visibility matrices and fcn_BoundedAStar_generateCostGraph can create cost matrices (cgraph) and heuristic cost vectors (hvec)
%
% EXAMPLES:
%
% See the script: script_test_fcn_BoundedAStar_AStar3d
% for a full test suite.
%
% This function was written on summer 2023 by Steve Harnett
% Questions or comments? contact sjharnett@psu.edu

%
% REVISION HISTORY:
%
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

% TO DO:
% -- fill in to-do items here.

%% Debugging and Input checks
% Check if flag_max_speed set. This occurs if the fig_num variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 7; % The largest Number of argument inputs to the function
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
        narginchk(6,MAX_NARGIN);

        % Check the all_points input, make sure it has 4 columns
        fcn_DebugTools_checkInputsToFunctions(...
            all_pts, '4column_of_numbers');

        % Check the start input, make sure it has 4 columns
        fcn_DebugTools_checkInputsToFunctions(...
            start, '4column_of_numbers');

        % Check the finish input, make sure it has 4 columns. A phantom goal
        % (see fcn_BoundedAStar_createPhantomGoal) has NaN for x, y and t, but
        % every goal needs an ID
        if ~isnumeric(finish) || size(finish,2)~=4 || any(isnan(finish(:,4)))
            error('BoundedAStar:Astar3d:finish','The finish input must have 4 columns of numbers (x,y,t,id), with an ID in every row.');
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
    hold on;
    box on;
    view(3);
    fcn_INTERNAL_formatTimespacePlot(axesHandle);

    if ~isempty(route)
        plot3(route(:,1),route(:,2),route(:,3),'-b','LineWidth',2);
    end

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


function fcn_INTERNAL_formatTimespacePlot(axesHandle)
% define figure properties
opts.width      = 12;
opts.height     = 9;
opts.fontType   = 'Times New Roman';
opts.fontSize   = 12;
fig = ancestor(axesHandle,'figure');
% scaling
fig.Units               = 'centimeters';
fig.Position(3)         = opts.width;
fig.Position(4)         = opts.height;
set(fig,'color','white')
% set text properties
set(fig.Children, ...
    'FontName',     'Times New Roman', ...
    'FontSize',     12);

% remove unnecessary white space
set(axesHandle,'LooseInset',max(get(axesHandle,'TightInset'), 0.02))
xlabel(axesHandle,'x [km]')
ylabel(axesHandle,'y [km]')
zlabel(axesHandle,'t [min]')
view(axesHandle,[36 30])
end % Ends fcn_INTERNAL_formatTimespacePlot