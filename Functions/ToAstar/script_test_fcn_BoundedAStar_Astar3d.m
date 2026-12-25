% script_test_fcn_BoundedAStar_Astar3d
% tests fcn_BoundedAStar_Astar3d

% Revision history
% 2025_08_18 - K. Hayes, kxh1031@psu.edu
% -- initial write of script
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - DEMO case 1 uses the 3D visibility graph (it gave 3D obstacles to the 2D
%   % function, which stopped with an error), and checks the route it gets
% - Added BUG cases 90005 (known routes, bug B005) and 90007 (cost with two
%   % goals, bug B007)
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added BUG case 90016 (phantom goal, bug B016)
% - TEST case 20001, which was empty, compares random graphs with several goals
%   % with MATLAB's own shortest path

%% Set up the workspace
close all

%% Code demos start here
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%   _____                              ____   __    _____          _
%  |  __ \                            / __ \ / _|  / ____|        | |
%  | |  | | ___ _ __ ___   ___  ___  | |  | | |_  | |     ___   __| | ___
%  | |  | |/ _ \ '_ ` _ \ / _ \/ __| | |  | |  _| | |    / _ \ / _` |/ _ \
%  | |__| |  __/ | | | | | (_) \__ \ | |__| | |   | |___| (_) | (_| |  __/
%  |_____/ \___|_| |_| |_|\___/|___/  \____/|_|    \_____\___/ \__,_|\___|
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Demos%20Of%20Code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 1

close all;
fprintf(1,'Figure: 1XXXXXX: DEMO cases\n');

%% DEMO case: interpolate along timespace polytope edges
fig_num = 10001;
titleString = sprintf('DEMO case: interpolate along timespace polytope edges');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Create polytope field
polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 25],[], ([100 100]), (-1));

% Trim polytopes on edge of boundary
trim_polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0.1 0.1 99.9 99.9], (-1));

% Shrink polytopes to form obstacle field
shrunk_polytopes = fcn_MapGen_polytopesShrinkEvenly(trim_polytopes, 2.5, (-1));

max_translation_distance = 0.15;
final_time = 20;
time_space_polytopes = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(shrunk_polytopes, max_translation_distance, final_time);

time_space_polytopes = fcn_BoundedAStar_makeFacetsFromVerts(time_space_polytopes);

all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(time_space_polytopes);


% define start and finish: cross the map, and arrive at any time from 10 to 20
start = [0 50 0];
finish = [100 50 10; 100 50 20];
dt = 5;
finish = fcn_BoundedAStar_interpolateRouteInTime(finish,dt);
num_finish_pts = size(finish,1);

% interpolate vertices in time
[verts, time_space_polytopes] = fcn_BoundedAStar_interpolatePolytopesInTime(time_space_polytopes,dt);
verts = verts(:,1:3);

% create vgraph
speed_limit = 20;
vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, dt, (-1));

% add the point IDs: vertices first, then start, then finish points
num_verts = size(verts,1);
all_pts = [verts (1:num_verts)'];
start   = [start num_verts+1];
finish  = [finish num_verts+1+(1:num_finish_pts)'];

% create cost graph and heuristic vector
mode = 'xyz or xyt';
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, mode, -1);

% plan path
[cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, all_pts, start, finish, fig_num);


sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(route));

% Check variable sizes
% Npoly = 10;
% assert(isequal(Npoly,length(time_space_polytopes))); 

% Check variable values
assert(isequal(route(1,:),start));
assert(ismember(route(end,:),finish,'rows'));
for ith_leg = 1:size(route,1)-1
    assert(vgraph(route(ith_leg,4),route(ith_leg+1,4))==1); % every leg is free
end
assert(abs(cost - sum(vecnorm(diff(route(:,1:3)),2,2)))<1e-9);

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));


%% Test cases start here. These are very simple, usually trivial
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  _______ ______  _____ _______ _____
% |__   __|  ____|/ ____|__   __/ ____|
%    | |  | |__  | (___    | | | (___
%    | |  |  __|  \___ \   | |  \___ \
%    | |  | |____ ____) |  | |  ____) |
%    |_|  |______|_____/   |_| |_____/
%
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=TESTS
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 2

close all;
fprintf(1,'Figure: 2XXXXXX: TEST mode cases\n');

%% TEST case: random graphs with several goals, compared with MATLAB's own shortest path
fig_num = 20001;
titleString = sprintf('TEST case: random graphs with several goals, compared with MATLAB''s own shortest path');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);

% 300 sets of 12 points in x, y and t, with 1 to 3 goals. In half of them each
% leg costs 1 to 4 times its length. The function used to stop as soon as it saw
% a goal, which then need not be the best one
rng(22);
Npoints = 12;
Nunreachable = 0;
for ith_graph = 1:300
    Nfinishes = randi(3);
    all_pts = [100*rand(Npoints,3) (1:Npoints)'];
    points = all_pts(1:end-1-Nfinishes,:);
    start  = all_pts(end-Nfinishes,:);
    finish = all_pts(end-Nfinishes+1:end,:);
    vgraph = double(rand(Npoints)<0.2); % one-way: 1 at (i,j) means that i sees j
    vgraph(1:Npoints+1:end) = 1;
    [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(points, start, finish, 'xyz or xyt', -1);
    if mod(ith_graph,2)==0
        cgraph = cgraph.*(1+3*rand(Npoints));
    end

    [cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, points, start, finish, -1);

    expectedCost = min(distances(digraph(cgraph.*vgraph), start(4), finish(:,4)));
    if isinf(expectedCost)
        Nunreachable = Nunreachable+1;
        assert(isinf(cost) && isempty(route));
    else
        assert(abs(cost-expectedCost)<1e-6);
        assert(isequal(route(1,:),start) && ismember(route(end,:),finish,'rows'));
        legs = sub2ind(size(cgraph),route(1:end-1,4),route(2:end,4));
        assert(all(vgraph(legs)==1)); % every leg is allowed
        assert(abs(sum(cgraph(legs))-cost)<1e-6); % the route costs what is reported
    end
end
assert(Nunreachable>5 && Nunreachable<295); % both kinds were tested


%% Fast Mode Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ______        _     __  __           _        _______        _
% |  ____|      | |   |  \/  |         | |      |__   __|      | |
% | |__ __ _ ___| |_  | \  / | ___   __| | ___     | | ___  ___| |_ ___
% |  __/ _` / __| __| | |\/| |/ _ \ / _` |/ _ \    | |/ _ \/ __| __/ __|
% | | | (_| \__ \ |_  | |  | | (_) | (_| |  __/    | |  __/\__ \ |_\__ \
% |_|  \__,_|___/\__| |_|  |_|\___/ \__,_|\___|    |_|\___||___/\__|___/
%
%
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Fast%20Mode%20Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 8

close all;
fprintf(1,'Figure: 8XXXXXX: FAST mode cases\n');

%% Basic example - NO FIGURE
fig_num = 80001;
fprintf(1,'Figure: %.0f: FAST mode, empty fig_num\n',fig_num);
figure(fig_num); close(fig_num);

% dataSetNumber = 9;
% 
% % Load some test data 
% tempXYdata = fcn_INTERNAL_loadExampleData(dataSetNumber);
% 
% start_definition = [10 3 0 0]; % Radius 10, 3 points must pass near [0,0]
% end_definition = [30 3 0 -60]; % Radius 30, 3 points must pass near [0,-60]
% excursion_definition = []; % empty
% 
% [cell_array_of_lap_indices, ...
%     cell_array_of_entry_indices, cell_array_of_exit_indices] = ...
%     fcn_Laps_breakDataIntoLapIndices(...
%     tempXYdata,...
%     start_definition,...
%     end_definition,...
%     excursion_definition,...
%     ([]));
% 
% % Check variable types
% assert(iscell(cell_array_of_lap_indices));
% assert(iscell(cell_array_of_entry_indices));
% assert(iscell(cell_array_of_exit_indices));
% 
% % Check variable sizes
% Nlaps = 3;
% assert(isequal(Nlaps,length(cell_array_of_lap_indices))); 
% assert(isequal(Nlaps,length(cell_array_of_entry_indices))); 
% assert(isequal(Nlaps,length(cell_array_of_exit_indices))); 
% 
% % Check variable values
% % Are the laps starting at expected points?
% assert(isequal(2,min(cell_array_of_lap_indices{1})));
% assert(isequal(102,min(cell_array_of_lap_indices{2})));
% assert(isequal(215,min(cell_array_of_lap_indices{3})));
% 
% % Are the laps ending at expected points?
% assert(isequal(88,max(cell_array_of_lap_indices{1})));
% assert(isequal(199,max(cell_array_of_lap_indices{2})));
% assert(isequal(293,max(cell_array_of_lap_indices{3})));
% 
% % Make sure plot did NOT open up
% figHandles = get(groot, 'Children');
% assert(~any(figHandles==fig_num));
% 
% 
% %% Basic fast mode - NO FIGURE, FAST MODE
% fig_num = 80002;
% fprintf(1,'Figure: %.0f: FAST mode, fig_num=-1\n',fig_num);
% figure(fig_num); close(fig_num);
% 
% dataSetNumber = 9;
% 
% % Load some test data 
% tempXYdata = fcn_INTERNAL_loadExampleData(dataSetNumber);
% 
% start_definition = [10 3 0 0]; % Radius 10, 3 points must pass near [0,0]
% end_definition = [30 3 0 -60]; % Radius 30, 3 points must pass near [0,-60]
% excursion_definition = []; % empty
% 
% [cell_array_of_lap_indices, ...
%     cell_array_of_entry_indices, cell_array_of_exit_indices] = ...
%     fcn_Laps_breakDataIntoLapIndices(...
%     tempXYdata,...
%     start_definition,...
%     end_definition,...
%     excursion_definition,...
%     (-1));
% 
% % Check variable types
% assert(iscell(cell_array_of_lap_indices));
% assert(iscell(cell_array_of_entry_indices));
% assert(iscell(cell_array_of_exit_indices));
% 
% % Check variable sizes
% Nlaps = 3;
% assert(isequal(Nlaps,length(cell_array_of_lap_indices))); 
% assert(isequal(Nlaps,length(cell_array_of_entry_indices))); 
% assert(isequal(Nlaps,length(cell_array_of_exit_indices))); 
% 
% % Check variable values
% % Are the laps starting at expected points?
% assert(isequal(2,min(cell_array_of_lap_indices{1})));
% assert(isequal(102,min(cell_array_of_lap_indices{2})));
% assert(isequal(215,min(cell_array_of_lap_indices{3})));
% 
% % Are the laps ending at expected points?
% assert(isequal(88,max(cell_array_of_lap_indices{1})));
% assert(isequal(199,max(cell_array_of_lap_indices{2})));
% assert(isequal(293,max(cell_array_of_lap_indices{3})));
% 
% % Make sure plot did NOT open up
% figHandles = get(groot, 'Children');
% assert(~any(figHandles==fig_num));
% 
% 
% %% Compare speeds of pre-calculation versus post-calculation versus a fast variant
% fig_num = 80003;
% fprintf(1,'Figure: %.0f: FAST mode comparisons\n',fig_num);
% figure(fig_num);
% close(fig_num);
% 
% dataSetNumber = 9;
% 
% % Load some test data 
% tempXYdata = fcn_INTERNAL_loadExampleData(dataSetNumber);
% 
% start_definition = [10 3 0 0]; % Radius 10, 3 points must pass near [0,0]
% end_definition = [30 3 0 -60]; % Radius 30, 3 points must pass near [0,-60]
% excursion_definition = []; % empty
% 
% 
% Niterations = 50;
% 
% % Do calculation without pre-calculation
% tic;
% for ith_test = 1:Niterations
%     % Call the function
%     [cell_array_of_lap_indices, ...
%         cell_array_of_entry_indices, cell_array_of_exit_indices] = ...
%         fcn_Laps_breakDataIntoLapIndices(...
%         tempXYdata,...
%         start_definition,...
%         end_definition,...
%         excursion_definition,...
%         ([]));
% end
% slow_method = toc;
% 
% % Do calculation with pre-calculation, FAST_MODE on
% tic;
% for ith_test = 1:Niterations
%     % Call the function
%     [cell_array_of_lap_indices, ...
%         cell_array_of_entry_indices, cell_array_of_exit_indices] = ...
%         fcn_Laps_breakDataIntoLapIndices(...
%         tempXYdata,...
%         start_definition,...
%         end_definition,...
%         excursion_definition,...
%         (-1));
% end
% fast_method = toc;
% 
% % Make sure plot did NOT open up
% figHandles = get(groot, 'Children');
% assert(~any(figHandles==fig_num));
% 
% % Plot results as bar chart
% figure(373737);
% clf;
% hold on;
% 
% X = categorical({'Normal mode','Fast mode'});
% X = reordercats(X,{'Normal mode','Fast mode'}); % Forces bars to appear in this exact order, not alphabetized
% Y = [slow_method fast_method ]*1000/Niterations;
% bar(X,Y)
% ylabel('Execution time (Milliseconds)')
% 
% 
% % Make sure plot did NOT open up
% figHandles = get(groot, 'Children');
% assert(~any(figHandles==fig_num));


%% BUG cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ____  _    _  _____
% |  _ \| |  | |/ ____|
% | |_) | |  | | |  __    ___ __ _ ___  ___  ___
% |  _ <| |  | | | |_ |  / __/ _` / __|/ _ \/ __|
% | |_) | |__| | |__| | | (_| (_| \__ \  __/\__ \
% |____/ \____/ \_____|  \___\__,_|___/\___||___/
%
% See: http://patorjk.com/software/taag/#p=display&v=0&f=Big&t=BUG%20cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% All bug case figures start with the number 9

% close all;

%% BUG case: the planner finds known routes, and stops when there is none (B005)
fig_num = 90005;
fprintf(1,'Figure: %.0f: BUG case, known 3D routes\n',fig_num);

% Start (ID 2) to finish (ID 3) is 10 long, with point 1 halfway (3-4-5)
all_pts = [3 4 0 1];
start   = [0 0 0 2];
finish  = [6 8 0 3];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xyz or xyt', -1);

% The finish is seen from the start: go straight, and plot it
vgraph = ones(3);
[cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, all_pts, start, finish, fig_num);
assert(abs(cost-10)<1e-9);
assert(isequal(route,[start; finish]));

% The finish is seen only from point 1: go through it
vgraph = [1 1 1; 1 1 0; 1 0 1];
[cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, all_pts, start, finish, -1);
assert(abs(cost-10)<1e-9);
assert(isequal(route,[start; all_pts; finish]));

% The finish is seen from nowhere: stop, with no route
vgraph = [1 1 0; 1 1 0; 0 0 1];
[cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, all_pts, start, finish, -1);
assert(isinf(cost));
assert(isempty(route));

%% BUG case: the cost belongs to the goal that is reached (B007)
fig_num = 90007;
fprintf(1,'Figure: %.0f: BUG case, cost with two goals\n',fig_num);

% Goal 3 is nearer, but nothing sees it. Goal 4 is reached through point 1, and
% that route is 5 + 5 long
all_pts = [3 4 0 1];
start   = [0 0 0 2];
finish  = [0 1 0 3; 6 8 0 4];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xyz or xyt', -1);
vgraph = [1 1 0 1; 1 1 0 0; 0 0 1 0; 1 0 0 1];
[cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, hvec, all_pts, start, finish, -1);
assert(isequal(route,[start; all_pts; finish(2,:)]));
assert(abs(cost-10)<1e-9);

%% BUG case: a phantom goal, which has no coordinates, is accepted (B016)
fig_num = 90016;
fprintf(1,'Figure: %.0f: BUG case, phantom goal\n',fig_num);

% Both goals are seen from the start. Goal 4 is 10 away and goal 3 is 5 away, so
% the best route goes to goal 3, and from there to the phantom goal at no cost
all_pts = [0 9 0 1];
start   = [0 0 0 2];
finish  = [3 4 0 3; 6 8 0 4];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xyz or xyt', -1);
vgraph = ones(4);
[vgraph, cgraph, hvec, phantomGoal, phantomPoints] = fcn_BoundedAStar_createPhantomGoal(vgraph, cgraph, hvec, finish, all_pts, -1);
assert(all(isnan(phantomGoal(1:3)))); % the phantom goal is a row of NaN with an ID

% Checking the inputs is on here, since there is no -1 at the end
[cost, route] = fcn_BoundedAStar_Astar3d(vgraph, cgraph, 0*hvec, phantomPoints, start, phantomGoal);
assert(abs(cost-5)<1e-9);
assert(isequaln(route,[start; finish(1,:); phantomGoal]));

% A goal without an ID is still refused
flagWasRefused = false;
try
    fcn_BoundedAStar_Astar3d(vgraph, cgraph, 0*hvec, phantomPoints, start, [6 8 0 nan]);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:Astar3d:finish');
end
assert(flagWasRefused);

%% Fail conditions
if 1==0
    %
        %% Fails because start_definition is not correct type
        
end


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