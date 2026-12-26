% script_test_fcn_BoundedAStar_planPathOnGraph.m
% tests fcn_BoundedAStar_planPathOnGraph.m

% Revision history
% 2025_07_28 - sbrennan@psu.edu
% -- wrote the code originally, using 
%    % script_test_fcn_Laps_breakDataIntoLapIndices as starter
% 2025_08_18 - K. Hayes, kxh1031@psu.edu
% -- updated demo cases
% 2025_11_02 - S. Brennan
% -- changed fcn_BoundedAStar_polytopesGenerateAllPtsTable 
%    % to fcn_Visibility_polytopesGenerateAllPtsTable
% -- then confirmed this script still works
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Replaced the FAST mode cases, which tested the Laps library, with cases
%   % that test this function
% - Calls the VGraph functions by their present names (fcn_VGraph_...)
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - TEST case 20001, which was empty, compares random graphs with MATLAB's own
%   % shortest path
% - Added BUG cases 90018 (no route) and 90019 (cost of the last leg)
% - Added TEST case 20002 (legs that cost more, and several finishes)
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls the graph planners by their new names (IVSG template)
% - Renamed from script_test_fcn_BoundedAStar_Astar, with its function
% - Added TEST cases: the old name still works; the figure number by name; and
%   % wrong inputs are refused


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

%% DEMO case: plan a path through a polytope field using A*
fig_num = 10001;
titleString = sprintf('DEMO case: plan a path through a polytope field using A*');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

repetitions = 1;
rep = 1;

% map generation control
% generate Voronoi tiling from Halton points
pt_density = 100; % point density used for generation
low_pts = 1:pt_density:(pt_density*(repetitions-1)+1); % lower bound of Halton set range
high_pts = pt_density:pt_density:pt_density*repetitions; % upper bound of Halton set range

% remove the edge polytope that extend past the high and low points
xlow = 0; xhigh = 1; ylow = 0; yhigh = 1;

% shink the polytopes so that they are no longer tiled
des_radius = 0.05; % desired average maximum radius
sigma_radius = 0.002; % desired standard deviation in maximum radii
min_rad = 0.0001; % minimum possible maximum radius for any obstacle
shrink_seed = 1111; % seed used for randomizing the shrinking process
des_cost = 0; % polytope traversal cost

% starting and finish coordinates
startPoint = [0 0.5];
endPoint   = [1 0.5];

% generate a new map
% generate Voronoi tiling from Halton points
low_pt = low_pts(rep); high_pt = high_pts(rep)-50; % range of Halton points to use to generate the tiling
tiled_polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [low_pt high_pt],[],[],-1);

% remove the edge polytope that extend past the high and low points
trim_polytopes  = fcn_MapGen_polytopesDeleteByAABB( tiled_polytopes, [0.001 0.001, 0.999 0.999], (-1));

% shink the polytopes so that they are no longer tiled
rng(shrink_seed) % set the random number generator with the shrink seed
shrunk_polytopes = fcn_MapGen_polytopesShrinkToRadius(trim_polytopes,des_radius,sigma_radius,min_rad, (-1));

des_cost = 0.1;
shrunk_polytopes = fcn_MapGen_polytopesSetCosts(shrunk_polytopes, des_cost, (-1));
if 1==1
    % NEW: 
    % create all_pts matrix
    all_pts = fcn_VGraph_polytopesGenerateAllPtsTable(shrunk_polytopes, startPoint, endPoint, -1);

    % Calculate the visibility graph
    % TO-DO - put into a visibility library later?
    [vgraph, visibility_results_all_pts] = ...
        fcn_VGraph_clearAndBlockedPointsGlobal(shrunk_polytopes, all_pts, all_pts, [], -1);

    % Generate the cost graph. Flag the cost type (using a string) to
    % calculate cost based on XY spatial distance only (not energy)
    mode = 'xy spatial only';
    [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), mode, -1);

    % Call the A-star algorithm to do the path plan
    [cost, path] = fcn_BoundedAStar_planPathOnGraph(...
        vgraph, cgraph, hvec, all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), shrunk_polytopes, (fig_num));

else
    % % OLD
    % % create all_pts matrix
    % all_pts = fcn_BoundedAStar_polytopesGenerateAllPtsTable(shrunk_polytopes, startPoint, endPoint, -1);
    % Npts = size(all_pts,1);
    % 
    % % plan path
    % % Add the start and finish points to the all_pts list. Give these the
    % % index of Npts plus 1 or 2, so that they are indexed as the last 2
    % % points. They have a special obstacle ID of -1 (because they aren't
    % % obstacles), and they are both flagged as start/end points.
    % start = [startPoint Npts+1 -1 1];
    % finish = [endPoint Npts+2 -1 1];
    % 
    % % Why are these repeated?
    % finishes = [all_pts; start; finish];
    % starts   = [all_pts; start; finish];
    % 
    % % Calculate the visibility graph
    % % TO-DO - put into a visibility library later?
    % [vgraph, visibility_results_all_pts] = fcn_Visibility_clearAndBlockedPointsGlobal(shrunk_polytopes, starts, finishes, [], -1);
    % 
    % % Generate the cost graph. Flag the cost type (using a string) to
    % % calculate cost based on XY spatial distance only (not energy)
    % mode = 'xy spatial only';
    % [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, mode, -1);
    % 
    % % Call the A-star algorithm to do the path plan
    % [cost, path] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts, start, finish, shrunk_polytopes, (fig_num));

end


sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(path));

% Check variable sizes
Npoints = 6;
assert(isequal(Npoints,length(path))); 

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

%% TEST case: random graphs, compared with MATLAB's own shortest path
fig_num = 20001;
titleString = sprintf('TEST case: random graphs, compared with MATLAB''s own shortest path');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);

% 300 sets of 12 points, where only some points see each other. In many of
% these the finish cannot be reached
rng(18);
Npoints = 12;
Nunreachable = 0;
for ith_graph = 1:300
    all_pts = [100*rand(Npoints,2) (1:Npoints)' ones(Npoints,1) zeros(Npoints,1)];
    vgraph = double(rand(Npoints)<0.12); % one-way: 1 at (i,j) means that i sees j
    vgraph(1:Npoints+1:end) = 1; % each point sees itself
    [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), 'xy spatial only', -1);

    [cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), [], -1);

    expectedCost = distances(digraph(cgraph.*vgraph), Npoints-1, Npoints); % inf if there is no route
    if isinf(expectedCost)
        Nunreachable = Nunreachable+1;
        assert(isinf(cost));
        assert(isempty(route));
    else
        assert(abs(cost-expectedCost)<1e-6);
        assert(abs(sum(vecnorm(diff(route(:,1:2)),2,2))-cost)<1e-6); % the route is as long as its cost
    end
end
assert(Nunreachable>10 && Nunreachable<290); % both kinds were tested

%% TEST case: legs that cost more than their length, and several finishes
fig_num = 20002;
titleString = sprintf('TEST case: legs that cost more than their length, and several finishes');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);

% As above, but each leg costs 1 to 4 times its length, and there are 1 to 3
% finishes. The function used to stop as soon as it saw the first finish, which
% then need not be the cheapest route
rng(22);
Npoints = 12;
for ith_graph = 1:300
    Nfinishes = randi(3);
    all_pts = [100*rand(Npoints,2) (1:Npoints)' ones(Npoints,1) zeros(Npoints,1)];
    points = all_pts(1:end-1-Nfinishes,:);
    start  = all_pts(end-Nfinishes,:);
    finish = all_pts(end-Nfinishes+1:end,:);
    vgraph = double(rand(Npoints)<0.2);
    vgraph(1:Npoints+1:end) = 1;
    [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(points, start, finish, 'xy spatial only', -1);
    cgraph = cgraph.*(1+3*rand(Npoints));

    [cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, points, start, finish, [], -1);

    expectedCost = min(distances(digraph(cgraph.*vgraph), start(3), finish(:,3)));
    if isinf(expectedCost)
        assert(isinf(cost) && isempty(route));
    else
        assert(abs(cost-expectedCost)<1e-6);
        assert(isequal(route(1,:),start) && ismember(route(end,:),finish,'rows'));
        legs = sub2ind(size(cgraph),route(1:end-1,3),route(2:end,3));
        assert(all(vgraph(legs)==1)); % every leg is allowed
        assert(abs(sum(cgraph(legs))-cost)<1e-6); % the route costs what is reported
    end
end


%% TEST case: the old name still works, and warns
fig_num = 20091;
fprintf(1,'Figure %.0f: TEST case: the old name still works, and warns\n',fig_num);

all_pts = [3 4 1 1 1];
start   = [0 0 2 -1 0];
finish  = [6 8 3 -1 0];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xy spatial only', -1);
inputs = {[1 1 1; 1 1 0; 1 0 1], cgraph, hvec, all_pts, start, finish, []};
newAnswers = cell(1,2); oldAnswers = newAnswers;
[newAnswers{:}] = fcn_BoundedAStar_planPathOnGraph(inputs{:});

clear fcn_BoundedAStar_Astar % it warns only at its first use
lastwarn('');
[oldAnswers{:}] = fcn_BoundedAStar_Astar(inputs{:});
[~,warningName] = lastwarn;

assert(abs(newAnswers{1}-10)<1e-9);
assert(isequaln(newAnswers,oldAnswers));
assert(strcmp(warningName,'BoundedAStar:renamedFunction'));

%% TEST case: the figure number by name and by position, and wrong inputs
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: the figure number by name and by position, and wrong inputs\n',fig_num);

all_pts = [3 4 1 1 1];
start   = [0 0 2 -1 0];
finish  = [6 8 3 -1 0];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xy spatial only', -1);
inputs = {[1 1 1; 1 1 0; 1 0 1], cgraph, hvec, all_pts, start, finish, []};
answers = cell(3,2);
[answers{1,:}] = fcn_BoundedAStar_planPathOnGraph(inputs{:},-1);
[answers{2,:}] = fcn_BoundedAStar_planPathOnGraph(inputs{:},FigNum=-1);
close all;
[answers{3,:}] = fcn_BoundedAStar_planPathOnGraph(inputs{:},FigNum=fig_num);
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% Each call must be refused with its own message
badCosts = cgraph; badCosts(2,1) = nan;
badCalls = {
    [inputs {fig_num, 'FigNum', fig_num}],                      'BoundedAStar:planPathOnGraph:optionGivenTwice'
    [inputs(1:3) {all_pts(:,1:4)} inputs(5:7)],                 'BoundedAStar:planPathOnGraph:allPts'
    [inputs(1:4) {[0 nan 2 -1 0]} inputs(6:7)],                 'BoundedAStar:planPathOnGraph:start'
    [inputs(1:5) {'finish'} inputs(7)],                         'BoundedAStar:planPathOnGraph:finish'
    [inputs(1) {badCosts} inputs(3:7)],                         'BoundedAStar:planPathOnGraph:cgraph'};
for ith_bad = 1:size(badCalls,1)
    foundName = 'no error';
    try
        fcn_BoundedAStar_planPathOnGraph(badCalls{ith_bad,1}{:});
    catch ME
        foundName = ME.identifier;
    end
    assert(strcmp(foundName,badCalls{ith_bad,2}));
end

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

% One box between start and finish; the shortest route goes under it
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
all_pts = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
vgraph = fcn_VGraph_clearAndBlockedPointsGlobal(box, all_pts, all_pts, [], -1);
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), 'xy spatial only', -1);

[cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), box, ([]));

% Check variable values
assert(isequal(4,size(route,1)));
assert(abs(cost-(2*sqrt(40^2+5^2)+20))<1e-6);

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));


%% Basic fast mode - NO FIGURE, FAST MODE
fig_num = 80002;
fprintf(1,'Figure: %.0f: FAST mode, fig_num=-1\n',fig_num);
figure(fig_num); close(fig_num);

% One box between start and finish; the shortest route goes under it
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
all_pts = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
vgraph = fcn_VGraph_clearAndBlockedPointsGlobal(box, all_pts, all_pts, [], -1);
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), 'xy spatial only', -1);

[cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), box, (-1));

% Check variable values
assert(isequal(4,size(route,1)));
assert(abs(cost-(2*sqrt(40^2+5^2)+20))<1e-6);

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));


%% Compare speeds of normal mode versus fast mode
fig_num = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',fig_num);
figure(fig_num);
close(fig_num);

% One box between start and finish; the shortest route goes under it
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
all_pts = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
vgraph = fcn_VGraph_clearAndBlockedPointsGlobal(box, all_pts, all_pts, [], -1);
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), 'xy spatial only', -1);

Niterations = 50;

% Do calculation in normal mode
tic;
for ith_test = 1:Niterations
    [cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), box, ([]));
end
slow_method = toc;

% Do calculation with FAST_MODE on
tic;
for ith_test = 1:Niterations
    [cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts(1:end-2,:), all_pts(end-1,:), all_pts(end,:), box, (-1));
end
fast_method = toc;

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));

% Plot results as bar chart
figure(373737);
clf;
hold on;

X = categorical({'Normal mode','Fast mode'});
X = reordercats(X,{'Normal mode','Fast mode'}); % Forces bars to appear in this exact order, not alphabetized
Y = [slow_method fast_method ]*1000/Niterations;
bar(X,Y)
ylabel('Execution time (Milliseconds)')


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

%% BUG case: the planner stops when there is no route (B018)
fig_num = 90018;
fprintf(1,'Figure: %.0f: BUG case, no route\n',fig_num);

% The finish (ID 3) is seen from nowhere. The function never ended
all_pts = [3 4 1 1 1];
start   = [0 0 2 -1 0];
finish  = [6 8 3 -1 0];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xy spatial only', -1);
vgraph = [1 1 0; 1 1 0; 0 0 1];
[cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts, start, finish, [], -1);
assert(isinf(cost));
assert(isempty(route));

% The same with a plot, which then shows no route
box.vertices = [2 4; 4 4; 4 6; 2 6; 2 4];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
[cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, hvec, all_pts, start, finish, box, fig_num);
assert(isinf(cost));
assert(isempty(route));

%% BUG case: the cost of the last leg comes from the cost graph (B019)
fig_num = 90019;
fprintf(1,'Figure: %.0f: BUG case, cost of the last leg\n',fig_num);

% The route goes through point 1 and is 5 + 5 long. Without a heuristic (zeros),
% the function gave 5
all_pts = [3 4 1 1 1];
start   = [0 0 2 -1 0];
finish  = [6 8 3 -1 0];
cgraph = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xy spatial only', -1);
vgraph = [1 1 1; 1 1 0; 1 0 1];
[cost, route] = fcn_BoundedAStar_planPathOnGraph(vgraph, cgraph, zeros(1,3), all_pts, start, finish, [], -1);
assert(isequal(route,[start; all_pts; finish]));
assert(abs(cost-10)<1e-9);

%% Fail conditions
if 1==0
    %
      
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

