function [path,cost,flagsAtLeastOnePointIsInPoly] = fcn_BoundedAStar_planPathThroughPolytopes(polytopes, startXY, finishXY, plannerMode,bounds,figNum,options)
% fcn_BoundedAStar_planPathThroughPolytopes 
% 
% sets up the information needed for the Dijkstra- Astar hybrid function
% and calls the function when the input polytopes are generated from the
% voronoi diagram
%
% FORMAT:
%
%    [path,cost,err] = fcn_BoundedAStar_planPathThroughPolytopes(...
%        polytopes, startXY, finishXY, plannerMode, ...
%        Bounds=bounds, FigNum=figNum)
%
% The options, such as FigNum, can be left out. The older form still works, with
% the options by position: ..., (bounds), (figNum)). It will be removed later.
%
% INPUTS:
%
%     polytopes: the obstacles, a structure array with the fields that the
%     MapGen library makes (vertices, xv, yv, distances, mean, area,
%     max_radius, cost)
%
%     startXY: the start point, [x y]
%
%     finishXY: the finish point, [x y]
%
%     plannerMode: string containing option for planner behavior that indicates the planner mode
%       "legacy" only goes around obstacles
%       "through at vertices" allows the planner to go through or around each obstacle
%           but only entering or exiting at vertices
%       "through or around" allows the planner to go through all obstacles or around all
%       "straight through" the planner only goes straight from the start to the goal, calculating the cost
%     
%     (optional inputs)
%
%     bounds: b-by-2 matrix of xy coordinates of the boundaries the path
%       planner must stay within, where b is the number of boundary points and
%       b>=3. If this argument not specified, there are no bounds.
%
%     figNum: a figure number to plot results. If set to -1, skips any
%     input checking or debugging, no figures will be generated, and sets
%     up code to maximize speed. As well, if given, this forces the
%     variable types to be displayed as output and as well makes the input
%     check process verbose
%
% OUTPUTS:
%
%    path: the mx5 matrix as produced by consisting of waypoints.  Each row
%    is a waypoint, and columns follow format of
%    (fcn_VGraph_polytopesGenerateAllPtsTable), namely:
%    [x-coordinate, y-coordinate, pointID, obstacleID, beginning or end of an obstacle set (1 or 0)]
%
%    cost: the total cost of the selected route
%    
%    err: 1 if the start or the finish is inside an obstacle, or on its side or
%    corner; path and cost are then empty. 0 otherwise
%
% DEPENDENCIES:
%
% fcn_BoundedAStar_planPath
% fcn_BoundedAStar_findGapOfPoint
% fcn_VGraph_polytopePointsInPolytopes
% fcn_VGraph_polytopesGenerateAllPtsTable
% fcn_MapGen_plotPolytopes (only for the plot)
%
% EXAMPLES:
%
% See the script:
% script_test_fcn_BoundedAStar_planPathThroughPolytopes
% for a full test suite.
%
% This function was written on 2019_06_13 by Seth Tau
% Questions or comments? sat5340@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
% As: fcn_algorithm_setup_bound_Astar_for_tiled_polytopes
% 2025_07_08 - K. Hayes, kxh1031@psu.edu
% -- Replaced fcn_general_calculation_euclidean_point_to_point_distance
%    with vector sum method 
%
% As: fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
% 2025_07_17 - K. Hayes
% -- Copied function from
%    fcn_algorithm_setup_bound_Astar_for_tiled_polytopes.m to follow library
%    conventions
% 2025_07_25 - K. Hayes
% -- fixed function formatting
% -- added input and debug checks
% 2025_07_29 - S. Brennan
% -- added plotting as part of standard debug output
% -- fixed incorrect argument list
% 2025_10_22 - K. Hayes
% -- changed all_pts generation to use
%    fcn_BoundedAStar_polytopesGenerateAllPtsTable instead of manually
% 2025_11_02 - S. Brennan
% -- changed fcn_BoundedAStar_polytopesGenerateAllPtsTable 
%    % to fcn_Visibility_polytopesGenerateAllPtsTable
%    % WARNING: inputs/outputs to this changed slightly. Function needs to 
%    % be rechecked
% 2025_11_13 - S. Brennan, sbrennan@psu.edu
% - fixed file name error:
%    % * from fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes
%    % * to fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
%    % * from start to startXY (for inputs to function)
%    % * from finish to finishXY (for inputs to function)
%    % * from start to startPointData for vertex vector of start point
%    % * from finish to finishPointData for vertex vector of finish point
% - fixed header strings
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B001: the start and finish rows are now left out of the points
%   % table given to the planner. With them, the planner stopped with an index
%   % error, or (with VGraph releases up to VGraph_v2025_11_21) returned a
%   % route straight through obstacles
% - Turned off a leftover debug plot (figure 9999) that opened on every call,
%   % also in fast mode, and could take the route line meant for figNum
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls the current functions instead of deprecated ones
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes,
%   % so that the name starts with a verb, as the IVSG template asks
% - Options can be given by name, such as FigNum=1 (IVSG template). Older calls,
%   % with the options by position, work as before
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B025: a figure number gave an error when the start or finish was
%   % inside an obstacle, and when no route was found
% - The inputs are checked, with MATLAB's own functions
% - Every plot command is given its axes, and the start and finish are plotted
%   % as two points of different color
% - The header describes polytopes, the start and the finish as they are
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - The header says that a start or finish on an obstacle's side counts as
%   % inside, as it did before. No change to the code

% TO-DO:
% - The part "add points for start and finish if on an edge" is never reached,
%   % since such a start or finish counts as inside. Remove it, or let a route
%   % start on a side

arguments
    polytopes
    startXY
    finishXY
    plannerMode
    bounds = [] % by position, as in older code
    figNum = [] % by position, as in older code
    options.Bounds = [] % by name
    options.FigNum = [] % by name
end

%% Take each option from the form that was used
if ~isempty(options.Bounds)
    if ~isempty(bounds)
        error('BoundedAStar:planPathThroughPolytopes:optionGivenTwice','Bounds was given twice, by position and by name.');
    end
    bounds = options.Bounds;
end
if ~isempty(options.FigNum)
    if ~isempty(figNum)
        error('BoundedAStar:planPathThroughPolytopes:optionGivenTwice','FigNum was given twice, by position and by name.');
    end
    figNum = options.FigNum;
end

%% Debugging and Input checks
% Check if flag_max_speed set. This occurs if the figure number is -1, which
% is not a valid figure number.
flag_max_speed = 0;
if isequal(figNum,-1)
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
        if ~isstruct(polytopes) || ~all(isfield(polytopes,{'vertices','xv','yv'}))
            error('BoundedAStar:planPathThroughPolytopes:polytopes','The polytopes input must be a structure array with the fields vertices, xv and yv.');
        end
        if ~isnumeric(startXY) || ~isequal(size(startXY),[1 2]) || any(isnan(startXY))
            error('BoundedAStar:planPathThroughPolytopes:startXY','The startXY input must be one point, [x y].');
        end
        if ~isnumeric(finishXY) || ~isequal(size(finishXY),[1 2]) || any(isnan(finishXY))
            error('BoundedAStar:planPathThroughPolytopes:finishXY','The finishXY input must be one point, [x y].');
        end
    end
end

% Does user want to show the plots?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && ~isempty(figNum) % Did the user give a figure number?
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

% check if the start or end are now within combined polytopes
flagThrowError = 0; % only gives soft errors errors that don't stop the code
flagEdgeCheck = 1; % checks for start or finish on polytope edges

 % check that start and end are outside of obstacles
[flagsAtLeastOnePointIsInPoly, startPolys, finishPolys] = ...
    fcn_VGraph_polytopePointsInPolytopes(startXY, finishXY, polytopes, flagThrowError, flagEdgeCheck, -1);

% flagsAtLeastOnePointIsInPoly = 0; 

% start and finish outside the polytopes?
if ~any(flagsAtLeastOnePointIsInPoly) 

    % add points for start and finish if on an edge
    if ~isnan(startPolys) % startXY is on obstacle
        vertices = polytopes(startPolys).vertices;
        start_gap = fcn_BoundedAStar_findGapOfPoint(startXY,vertices(:,1:2));
        new_verts = [vertices(1:start_gap,:); startXY; vertices(start_gap+1:end,:)];
        polytopes(startPolys).vertices = new_verts;
        polytopes(startPolys).xv = new_verts(1:end-1,1)';
        polytopes(startPolys).yv = new_verts(1:end-1,2)';
        polytopes(startPolys).distances = sum((new_verts(1:end-1,:) - new_verts(2:end,:)).^2,2).^0.5;
    end

    if ~isnan(finishPolys) % finishXY is on obstacle
        vertices = polytopes(finishPolys).vertices;
        finish_gap = fcn_BoundedAStar_findGapOfPoint(finishXY,vertices(:,1:2));
        new_verts = [vertices(1:finish_gap,:); finishXY; vertices(finish_gap+1:end,:)];
        polytopes(finishPolys).vertices = new_verts;
        polytopes(finishPolys).xv = new_verts(1:end-1,1)';
        polytopes(finishPolys).yv = new_verts(1:end-1,2)';
        polytopes(finishPolys).distances = sum((new_verts(1:end-1,:) - new_verts(2:end,:)).^2,2).^0.5;
    end


    % Generate all point information for path planning
    [pointsWithData, startPointData, finishPointData]  = ...
        fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, startXY, finishXY);

    % The planner wants a table of all points EXCEPT the start and finish.
    % Those two rows have obstacle ID -1; every obstacle point has 1 or more.
    pointsWithData = pointsWithData(pointsWithData(:,4)>0,:);

    %%%%%
    % Commented out this section on 2025_11_14 - no idea why it's needed
    %%%%%
    % point_tot = length([polytopes.xv]); % total number of vertices in the convex polytopes
    % % give the same information to the starting and ending points
    % if startPolys ~= -1 % on obstacle edge
    %     % find adjacent points
    %     adj_pts = pointsWithData(pointsWithData(:,4)==startPolys,:);
    % 
    %     start_id = adj_pts(start_gap+1,3);
    %     start_beg_end = pointsWithData(start_id,5);
    % else
    %     start_id = point_tot+1;
    %     start_beg_end = 0;
    % end
    % if finishPolys ~= 0 % on obstacle edge
    %     % find adjacent points
    %     adj_pts = pointsWithData(pointsWithData(:,4)==finishPolys);
    % 
    %     finish_id = adj_pts(finish_gap+1,3);
    %     finish_beg_end = pointsWithData(finish_id,5);
    % else
    %     finish_id = point_tot+2;
    %     finish_beg_end = 0;
    % end
    % 
    % % Set up start and finish points with IDs for planner processing
    % startPointData = [startXY start_id startPolys start_beg_end];
    % finishPointData = [finishXY finish_id finishPolys finish_beg_end];
    %%%%%

    % Impose bounds, if they exist
    if ~isempty(bounds)
        flagWithinBound = inpolygon(pointsWithData(:,1),pointsWithData(:,2),bounds(:,1),bounds(:,2));
        boundedPoints = pointsWithData(flagWithinBound,:); % bound points at the start
    else
        boundedPoints = pointsWithData;
    end

    % find valid points
    [~,ia,ic] = unique(boundedPoints(:,1:2),'rows','stable');
    h = accumarray(ic, 1);
    validPoints = boundedPoints(ia(h==1),:);

    % Create polytopes for finding ellipses %%%%%%%% needs debugging for 3+
    % verts in a straight line
    ellipse_polytopes = polytopes;
    
    % calculate path
    [cost,path] = fcn_BoundedAStar_planPath(startPointData,finishPointData,polytopes,pointsWithData,validPoints,plannerMode,ellipse_polytopes, (-1));

else % start or finish are inside the polytopes! cannot do anything
   path = [];
   cost = [];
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

    axesHandle = gca(figure(figNum)); % the axes in this figure
    hold(axesHandle,'on');

    allPointsPlotted = [[polytopes.xv]' [polytopes.yv]'; startXY; finishXY];
    minX = min(allPointsPlotted(:,1));
    minY = min(allPointsPlotted(:,2));
    maxX = max(allPointsPlotted(:,1));
    maxY = max(allPointsPlotted(:,2));

    scaleX = max(maxX - minX, eps); % never zero, which axis would refuse
    scaleY = max(maxY - minY, 0.1*scaleX);
    percentLarger = 0.3;
    new_axis = [minX-scaleX*percentLarger maxX+scaleX*percentLarger minY-scaleY*percentLarger maxY+scaleY*percentLarger];
    axis(axesHandle,new_axis);


    % Plot results
    plotFormat.LineWidth = 3;
    plotFormat.MarkerSize = 10;
    plotFormat.LineStyle = '-';
    plotFormat.Color = [0 0 1];

    % fillFormat = [1 0 0 0 0.5];
    fillFormat = [];
    h_plot = fcn_MapGen_plotPolytopes(polytopes, (plotFormat),(fillFormat),(figNum));
    set(h_plot,'DisplayName','Input: polytopes');
    plot(axesHandle,startXY(1),startXY(2),'gx','LineWidth',2,'DisplayName','Input: start');
    plot(axesHandle,finishXY(1),finishXY(2),'rx','LineWidth',2,'DisplayName','Input: finish');
    if ~isempty(path)
        plot(axesHandle,path(:,1),path(:,2),'k-','LineWidth',2,'DisplayName','Output: route');
    end
    box(axesHandle,'on');
    xlabel(axesHandle,'X Position');
    ylabel(axesHandle,'Y Position');

    legend(axesHandle,'Interpreter','none','Location','best');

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
