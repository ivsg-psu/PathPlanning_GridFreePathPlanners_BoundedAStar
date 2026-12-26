function [bugCrawlDistance] = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(intersectedPolytopes, intersections, startPointData, finishPointData,figNum,options)
% fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath
%
% Adds up all the distances between intersections along the start and
% finish using the "bug" algorithm. Distances are found around obstacles
% using the shortest perimeter distance around each intersected obstacle.
%
% FORMAT:
%
%    [bugCrawlDistance] = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(...
%        intersectedPolytopes, intersections, startPointData, finishPointData, ...
%        FigNum=figNum)
%
% The options, such as FigNum, can be left out. The older form still works, with
% the options by position: ..., (figNum)). It will be removed later.
%
% INPUTS:
%
%   intersectedPolytopes: a 1-by-p seven field structure of intersected polytopes,
%   where p = number of intersected polytopes, with fields:
%
%   intersections: a 1-by-f three field structure of intersection information, where
%   f = number of finish points, with fields:
%       points: i-by-2 matrix of xy coordinates, where i=number of intersections
%       index: 1-by-i vector of intersecting line indices
%       obstacles: 1-by-i vector of obstacles intersecting the line
%
%   startPointData:  a 1-by-5 vector of starting point information, including:
%       x-coordinate
%       y-coordinate
%       point id number
%       obstacle id number
%       beginning/ending indication (1 if the point is a beginning or ending
%           point and 0 otherwise)
%       Ex: [x y point_id obs_id beg_end]
%
%   finishPointData: a 1-by-5 vector of ending point information, including the same
%   information as START
%
%   (optional inputs)
%
%   figNum: a figure number to plot results. If set to -1, skips any
%     input checking or debugging, no figures will be generated, and sets
%     up code to maximize speed. As well, if given, this forces the
%     variable types to be displayed as output and as well makes the input
%     check process verbose
%
% OUTPUTS:
%   bugCrawlDistance: sum of all the distances between intersections and along
%   minimum perimeters. If the start or finish is inside an obstacle, or the
%   line meets an obstacle exactly in a corner, it is a larger value instead,
%   which is long enough for the planner's search
%
% DEPENDENCIES:
%
%   fcn_BoundedAStar_calculateDualPerimeters
%   fcn_MapGen_plotPolytopes (only for the plot)
%
% EXAMPLES:
%
% See the script:
% script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath
% for a full test suite.
%
% This function was written on 2018_11_17 by Seth Tau
% Questions or comments? sat5340@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
% As: fcn_bounding_ellipse_min_perimeter_path
% 2018_11_17 by Seth Tau
% - first write of the code
%
% As: fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath
% 2025_07_08 - K. Hayes, kxh1031@psu.edu
% -- Replaced fcn_general_calculation_euclidean_point_to_point_distance
%    with vector sum method
% -- copied to new function from fcn_bounding_ellipse_min_perimeter_path.m
%    to follow library convention
% 2025_07_25 - K. Hayes
% -- fixed function format
% -- added input checking and debugging
% 2025_07_25 - S. Brennan, sbrennan@psu.edu
% - Cleaned up documentation
% - Removed extra figure call in Inputs area
% - Cleaned up variables for consistency and clarity
%   % * fig_num to figNum
%   % * int_polytopes to intersectedPolytopes
%   % * start to startPointData
%   % * finish to finishPointData
%   % * max_dist to bugCrawlDistance
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B017: when the line met an obstacle exactly in a corner, the
%   % result could be shorter than the best route, or even than the straight
%   % line, and the planner could find no route
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls functions by their new names (IVSG template)
% - Options can be given by name, such as FigNum=1 (IVSG template). Older calls,
%   % with the options by position, work as before
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Input checks use MATLAB's own functions, not DebugTools
% - A figure number shows the line and the obstacles it crosses (before, it
%   % showed nothing)
% - The plot has solid lines only

% TO-DO:
% (none)

arguments
    intersectedPolytopes
    intersections
    startPointData
    finishPointData
    figNum = [] % by position, as in older code
    options.FigNum = [] % by name
end

%% Take each option from the form that was used
if ~isempty(options.FigNum)
    if ~isempty(figNum)
        error('BoundedAStar:calculateBoundingEllipseMinPerimPath:optionGivenTwice','FigNum was given twice, by position and by name.');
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
        % Check the start and finish inputs, make sure they have 5 columns
        if ~isnumeric(startPointData) || size(startPointData,2)~=5 || any(isnan(startPointData),'all')
            error('BoundedAStar:calculateBoundingEllipseMinPerimPath:startPointData','The startPointData input must have 5 columns of numbers.');
        end
        if ~isnumeric(finishPointData) || size(finishPointData,2)~=5 || any(isnan(finishPointData),'all')
            error('BoundedAStar:calculateBoundingEllipseMinPerimPath:finishPointData','The finishPointData input must have 5 columns of numbers.');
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

allIntersectedPolytopes = intersectedPolytopes; % the walk below removes obstacles from its list as it passes them

try % try block the entire function so if it fails for being inside a polytope, we can just assume
    % a large boundary

    % TODO @sjharnett replace bug planner with estimated R_lc function to define boundary in
    % new heuristic bounded A*
    %% starting values
    bugCrawlDistance = 0; % start the bugCrawlDistance at 0
    points = intersections.points; % pull the intersection points from intersections
    obstacles = intersections.obstacles; % pull the obstacles from the intersections

    %% find if start and/or end points are on obstacles
    startpt = startPointData(1:2);
    startobs = 0; % default value
    for obs = 1:size(intersectedPolytopes,2)
        [~,on] = inpolygon(startPointData(1),startPointData(2),intersectedPolytopes(obs).vertices(:,1),intersectedPolytopes(obs).vertices(:,2));
        if on % if we start on an obstacle we intersect
            %         uobs = unique(intersections.obstacles); % intersected obstacles with no repeats
            startobs = intersections.obstacles(obs); % obstacle started on
            break
        end
    end
    finishpt = finishPointData(1:2);
    finishobs = 0; % default value
    for obs = 1:size(intersectedPolytopes,2)
        [~,on] = inpolygon(finishPointData(1),finishPointData(2),intersectedPolytopes(obs).vertices(:,1),intersectedPolytopes(obs).vertices(:,2));
        if on % if we start on an obstacle we intersect
            uobs = unique(intersections.obstacles); % intersected obstacles with no repeats
            finishobs = uobs(obs); % obstacle ended on
            break
        end
    end
    %% calculate the sum of distances between intersections and around perimeters
    % find the distance to each intersection from the starting point
    dist = round(sum((ones(size(points,1),1)*startpt - points).^2,2).^0.5,10);
    while ~isempty(points) % points not empty
        if startobs ~= 0 && bugCrawlDistance == 0 % starting on an obstacle
            ind = find(obstacles==startobs,1); % index corresponding to that obstacle
            %         min_dist = 0;
            %%%%%%%%%%%%%%%%%%%%%%%%%%
            xing1 = startpt; % starting point is first perimeter point
            polytope = intersectedPolytopes(ind);
            curobs = startobs;%% current obstacle
        else
            min_dist = min(dist); % find the minimum of the distances
            ind = find(abs(dist-min_dist) < 1e-15); % index of closest intersection
            if (length(ind) > 1) && (sum(obstacles(ind)==startobs)>0)
                ind = ind(obstacles(ind)==startobs);
            end
            %%%%%%%%%%%%%%%%%%%%%%%%%%%%
            bugCrawlDistance = bugCrawlDistance + min_dist; % add the distance to the bugCrawlDistance
            xing1 = points(ind,:); % set closest point as first perimeter point
            polytope = intersectedPolytopes(ind); % polytope of interest
            intersectedPolytopes(ind) = []; % remove polytope
            points(ind,:) = []; % remove point
            dist = dist - dist(ind); % remove extra distance
            dist(ind) = []; % remove distance
            curobs = obstacles(ind);
            obstacles(ind) = []; % remove obstacle
        end

        % find furthest point on current obstacle
        f_ind = find(dist == max(dist(obstacles == curobs)));
        if (length(f_ind) > 1) && (sum(obstacles(f_ind)==curobs)>0)
            ind2 = f_ind(obstacles(f_ind)==curobs);
        else
            ind2 = f_ind;
        end
        xing2 = points(ind2,:);

        % remove all points and obstacles in between
        rem_ind = (dist >= 0).*(dist < min(dist(f_ind)))==1;
        rem_ind(ind2) = true; % remove last point as well
        intersectedPolytopes(rem_ind) = []; % remove polytope
        points(rem_ind,:) = []; % remove point
        dist = dist - dist(ind2); % remove extra distance
        dist(rem_ind) = []; % remove distance
        obstacles(rem_ind) = []; % remove obstacle

        %     % assigne values to find the perimeter
        %     if sum(obstacles == obstacles(ind)) == 1 % only intersecting an obstacle once
        %         if obstacles(ind) == startobs % on starting obstacle away from the end
        %             xing1 = startpt; % starting point is first perimeter point
        %             xing2 = points(ind,:); % closest intersection is the next perimeter point
        %             points(ind,:) = []; % remove point
        %             dist = dist - dist(ind); % remove extra distance
        %             dist(ind) = []; % remove distance
        %             obstacles(ind) = []; % remove obstacle
        %             polytope = intersectedPolytopes(ind); % polytope of interest
        %             intersectedPolytopes(ind) = []; % remove polytope
        %         elseif obstacles(ind) == finishobs % on ending obstacle
        %             break % reached the last straight (this shouldn't occur)
        %         else % some sort of single intersection
        %             [in,on] = inpolygon(startpt(1),startpt(2),intersectedPolytopes(ind).xv,intersectedPolytopes(ind).yv);
        %             if in && ~on % point within obstacle
        %                 error('Possible point within obstacle') % removed to allow
        %             else % hitting single vertex on obstacle
        %                 bugCrawlDistance = bugCrawlDistance + min_dist; % distance to reach that point
        %                 xing1 = points(ind,:); % closest intersection is the next perimeter point
        %                 xing2 = points(ind,:); % closest intersection is the next perimeter point
        %                 points(ind,:) = []; % remove point
        %                 dist = dist - dist(ind); % remove extra distance
        %                 dist(ind) = []; % remove distance
        %                 obstacles(ind) = []; % remove obstacle
        %                 polytope = intersectedPolytopes(ind); % polytope of interest
        %                 intersectedPolytopes(ind) = []; % remove polytope
        %             end
        %         end
        %     else % intersecting an obstacle multiple times
        %         if obstacles(ind) == startobs % point of interest on starting obstacle
        %             xing1 = startpt;
        %             polytope = intersectedPolytopes(startobs);
        %             curobs = startobs;
        %         else
        %             bugCrawlDistance = bugCrawlDistance + min_dist; % add the distance to the bugCrawlDistance
        %             xing1 = points(ind,:); % set closest point as first perimeter point
        %             polytope = intersectedPolytopes(ind); % polytope of interest
        %             intersectedPolytopes(ind) = []; % remove polytope
        %             points(ind,:) = []; % remove point
        %             dist(ind) = []; % remove distance
        %             curobs = obstacles(ind);
        %             obstacles(ind) = []; % remove obstacle
        %         end
        %
        %         % find furthest point on current obstacle
        %         ind = find(dist == max(dist(obstacles == curobs)));
        %         if (length(ind) > 1) && (sum(obstacles(ind)==curobs)>0)
        %             ind = ind(obstacles(ind)==curobs);
        %         end
        %         xing2 = points(ind,:);
        %
        %         % remove all points and obstacles in between
        %         rem_ind = (dist >= min_dist).*(dist <= dist(ind))==1;
        %         intersectedPolytopes(rem_ind) = []; % remove polytope
        %         points(rem_ind,:) = []; % remove point
        %         dist = dist - dist(ind); % remove extra distance
        %         dist(rem_ind) = []; % remove distance
        %         obstacles(rem_ind) = []; % remove obstacle
        %     end
        % calculate the perimeters
        [perimeter1,perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2);
        % add the smallest perimeter to the bugCrawlDistance
        if perimeter1 < perimeter2
            bugCrawlDistance = bugCrawlDistance + perimeter1;
        else
            bugCrawlDistance = bugCrawlDistance + perimeter2;
        end
        startpt = xing2; % make xing2 the next starting point
    end
    % add the distance from the last intersection to the end point
    bugCrawlDistance = bugCrawlDistance + sum((startpt - finishpt).^2,2).^0.5;
catch
    % The walk fails when the start or finish is inside a polytope, and when the
    % line meets a polytope exactly in a corner. Then give a length that is
    % surely long enough, since the planner searches only for routes up to it.
    % The shorter way around a polytope is never longer than half its perimeter,
    % so the straight line plus half of every perimeter is enough. Use at least
    % double the distance between start and finish, as before
    straightDistance = norm(startPointData(1:2) - finishPointData(1:2));
    [~,firstOfEach] = unique(intersections(1).obstacles); % each obstacle once, not once per crossing
    halfPerimeters = 0;
    for ith_poly = firstOfEach(:)'
        corners = allIntersectedPolytopes(ith_poly).vertices;
        sides = diff([corners; corners(1,:)]); % the last side has no length if the corners already close
        halfPerimeters = halfPerimeters + sum(sum(sides.^2,2).^0.5)/2;
    end
    bugCrawlDistance = max(2*straightDistance, straightDistance + halfPerimeters);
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

    % Each obstacle once: the list has one entry per crossing
    [~,firstOfEach] = unique(intersections(1).obstacles);
    if ~isempty(firstOfEach)
        plotFormat.Color = [0 0 1];
        plotFormat.LineWidth = 2;
        h_plot = fcn_MapGen_plotPolytopes(allIntersectedPolytopes(firstOfEach),plotFormat,[],figNum);
        set(h_plot,'DisplayName','Input: crossed obstacles');
        plot(axesHandle,intersections(1).points(:,1),intersections(1).points(:,2),'ro','LineWidth',2,'DisplayName','Input: crossings');
    end
    plot(axesHandle,[startPointData(1) finishPointData(1)],[startPointData(2) finishPointData(2)],'k-','LineWidth',2,'DisplayName','Input: line from start to finish');
    title(axesHandle,sprintf('Longest length to search: %.4g',bugCrawlDistance));
    legend(axesHandle,'Interpreter','none','Location','best');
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
