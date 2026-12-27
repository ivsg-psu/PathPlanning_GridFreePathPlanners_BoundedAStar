% script_test_fcn_BoundedAStar_planPathOnGraph3D
% tests fcn_BoundedAStar_planPathOnGraph3D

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
% - Removed commented-out tests that were left from the Laps library
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls the graph planners by their new names (IVSG template)
% - Renamed from script_test_fcn_BoundedAStar_Astar3d, with its function
% - Added TEST cases: the old name still works; the figure number by name; and
%   % wrong inputs are refused
% - BUG case 90016 makes its phantom goal itself, since the function that made
%   % it is in Archive now
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses fcn_VGraph_3dGraphGlobal, from the VGraph library
% - Added TEST case 20093: the three old names of functions that live in the
%   % VGraph library now still work
% - Uses the Timespace library for the moving obstacles, and added TEST case
%   % 20094: the old names of those functions still work
% - Added BUG case 90028 (a moving box on a small map, bug B028)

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
time_space_polytopes = fcn_Timespace_makePolyhedraFromPolygons(shrunk_polytopes, max_translation_distance, final_time);

time_space_polytopes = fcn_Timespace_makeFacetsFromVerts(time_space_polytopes);

all_surfels = fcn_Timespace_makeSurfelsFromFacets(time_space_polytopes);


% define start and finish: cross the map, and arrive at any time from 10 to 20
start = [0 50 0];
finish = [100 50 10; 100 50 20];
dt = 5;
finish = fcn_Timespace_interpolateRouteInTime(finish,dt);
num_finish_pts = size(finish,1);

% interpolate vertices in time
[verts, time_space_polytopes] = fcn_Timespace_interpolatePolytopesInTime(time_space_polytopes,dt);
verts = verts(:,1:3);

% create vgraph
speed_limit = 20;
vgraph = fcn_VGraph_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, FigNum=-1);

% add the point IDs: vertices first, then start, then finish points
num_verts = size(verts,1);
all_pts = [verts (1:num_verts)'];
start   = [start num_verts+1];
finish  = [finish num_verts+1+(1:num_finish_pts)'];

% create cost graph and heuristic vector
mode = 'xyz or xyt';
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, mode, -1);

% plan path
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, all_pts, start, finish, fig_num);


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

    [cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, points, start, finish, -1);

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


%% TEST case: the old name still works, and warns
fig_num = 20091;
fprintf(1,'Figure %.0f: TEST case: the old name still works, and warns\n',fig_num);

all_pts = [3 4 0 1];
start   = [0 0 0 2];
finish  = [6 8 0 3];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xyz or xyt', -1);
inputs = {[1 1 1; 1 1 0; 1 0 1], cgraph, hvec, all_pts, start, finish};
newAnswers = cell(1,2); oldAnswers = newAnswers;
[newAnswers{:}] = fcn_BoundedAStar_planPathOnGraph3D(inputs{:});

clear fcn_BoundedAStar_Astar3d % it warns only at its first use
lastwarn('');
[oldAnswers{:}] = fcn_BoundedAStar_Astar3d(inputs{:});
[~,warningName] = lastwarn;

assert(abs(newAnswers{1}-10)<1e-9);
assert(isequaln(newAnswers,oldAnswers));
assert(strcmp(warningName,'BoundedAStar:renamedFunction'));

%% TEST case: the old names of the 3D functions in the VGraph library still work, and warn
fig_num = 20093;
fprintf(1,'Figure %.0f: TEST case: old names of functions in the VGraph library still work\n',fig_num);

% A wall from (4,-1) to (4,1) that stands still from time 0 to 10, between the
% start and the finish. The old names take the inputs in the old order
clear wall
wall.vertices = [4 -1 0 1; 4 1 0 2; 4 1 10 2; 4 -1 10 1];
corners = wall.vertices(:,1:3);
surfels = [corners(1,:) corners(2,:) corners(3,:); corners(1,:) corners(3,:) corners(4,:)];
start = [0 0 0]; finish = [8 0 10]; newPoints = [0 5 1; 8 5 9];
oldGraph = fcn_VGraph_3dGraphGlobal(corners, start, finish, surfels, 100, wall);
cases = {
    'fcn_Visibility_3dGraphGlobal',{corners,start,finish,surfels,100,wall,5,-1},oldGraph
    'fcn_Visibility_3dGraphAddPoints',{corners,start,finish,surfels,100,newPoints,oldGraph,-1,wall},fcn_VGraph_3dGraphAddPoints(corners,start,finish,surfels,100,wall,newPoints,oldGraph)
    'fcn_Visibility_3dEdgesThroughObstacles',{[0 0 0; 0 5 0],[8 0 10; 8 5 10],surfels,wall},fcn_VGraph_3dEdgesThroughObstacles([0 0 0; 0 5 0],[8 0 10; 8 5 10],surfels,wall)};
for ith_case = 1:size(cases,1)
    clear(cases{ith_case,1}) % it warns only at its first use
    lastwarn('');
    oldAnswer = feval(cases{ith_case,1},cases{ith_case,2}{:});
    [~,warningName] = lastwarn;
    assert(isequal(oldAnswer,cases{ith_case,3}));
    assert(strcmp(warningName,'BoundedAStar:renamedFunction'));
end
assert(oldGraph(5,6)==0);                % the wall is in the way from start to finish
assert(all(cases{2,3}([5 7 8],[7 8])==[1 1; 1 1; 0 1],'all')); % the way around it, forward in time only

% Without the obstacles, the old function gave a graph that is not safe. Now
% that is an error
foundName = 'no error';
try
    fcn_Visibility_3dGraphAddPoints(corners,start,finish,surfels,100,newPoints,oldGraph,-1);
catch ME
    foundName = ME.identifier;
end
assert(strcmp(foundName,'VGraph:Visibility3dEdgesThroughObstacles:noTimeSpacePolytopes'));

%% TEST case: the old names of the functions in the Timespace library still work, and warn
fig_num = 20094;
fprintf(1,'Figure %.0f: TEST case: old names of functions in the Timespace library still work\n',fig_num);

clear square
square.xv = [1 2 2 1];
square.yv = [1 1 2 2];
rng(1); moving = fcn_Timespace_makePolyhedraFromPolygons(square,0.5,10);
facets = fcn_Timespace_makeFacetsFromVerts(moving);
cases = {
    'fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons',{square,0.5,10},moving
    'fcn_BoundedAStar_makeFacetsFromVerts',{moving},facets
    'fcn_BoundedAStar_makeTriangularSurfelsFromFacets',{facets,-1},fcn_Timespace_makeSurfelsFromFacets(facets)
    'fcn_BoundedAStar_interpolatePolytopesInTime',{moving,5},fcn_Timespace_interpolatePolytopesInTime(moving,5)
    'fcn_BoundedAStar_interpolateRouteInTime',{[0 0 0; 10 0 10],3},[0 0 0; 3 0 3; 6 0 6; 9 0 9; 10 0 10]
    'fcn_BoundedAStar_interpolateRouteSpatially',{[0 0; 1 0],0.25},[0 0; 0.25 0; 0.5 0; 0.75 0; 1 0]};
for ith_case = 1:size(cases,1)
    clear(cases{ith_case,1}) % it warns only at its first use
    lastwarn('');
    rng(1);
    oldAnswer = feval(cases{ith_case,1},cases{ith_case,2}{:});
    [~,warningName] = lastwarn;
    assert(isequal(oldAnswer,cases{ith_case,3}));
    assert(strcmp(warningName,'BoundedAStar:renamedFunction'));
end

% The animation is written into a temporary folder, for automatic testing only
startFolder = pwd;
testFolder = tempname;
mkdir(testFolder);
goBack = onCleanup(@() cd(startFolder));
cd(testFolder);
fcn_BoundedAStar_animateTimespacePathPlan([0 0 0],[3 0 2],moving,[0 0 0; 1.5 0 1; 3 0 2],1,[0 4],[0 4]);
assert(isscalar(dir('timespace_animation.gif')));
assert(3==numel(imfinfo('timespace_animation.gif')));
clear goBack

%% TEST case: the figure number by name and by position, and wrong inputs
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: the figure number by name and by position, and wrong inputs\n',fig_num);

all_pts = [3 4 0 1];
start   = [0 0 0 2];
finish  = [6 8 0 3];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xyz or xyt', -1);
inputs = {[1 1 1; 1 1 0; 1 0 1], cgraph, hvec, all_pts, start, finish};
answers = cell(3,2);
[answers{1,:}] = fcn_BoundedAStar_planPathOnGraph3D(inputs{:},-1);
[answers{2,:}] = fcn_BoundedAStar_planPathOnGraph3D(inputs{:},FigNum=-1);
close all;
[answers{3,:}] = fcn_BoundedAStar_planPathOnGraph3D(inputs{:},FigNum=fig_num);
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% Each call must be refused with its own message
badCalls = {
    [inputs {fig_num, 'FigNum', fig_num}],            'BoundedAStar:planPathOnGraph3D:optionGivenTwice'
    [inputs(1:3) {all_pts(:,1:3)} inputs(5:6)],       'BoundedAStar:planPathOnGraph3D:allPts'
    [inputs(1:4) {[0 nan 0 2]} inputs(6)],            'BoundedAStar:planPathOnGraph3D:start'
    [inputs(1:5) {'finish'}],                         'BoundedAStar:planPathOnGraph3D:finish'};
for ith_bad = 1:size(badCalls,1)
    foundName = 'no error';
    try
        fcn_BoundedAStar_planPathOnGraph3D(badCalls{ith_bad,1}{:});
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

% (no case yet)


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
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, all_pts, start, finish, fig_num);
assert(abs(cost-10)<1e-9);
assert(isequal(route,[start; finish]));

% The finish is seen only from point 1: go through it
vgraph = [1 1 1; 1 1 0; 1 0 1];
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, all_pts, start, finish, -1);
assert(abs(cost-10)<1e-9);
assert(isequal(route,[start; all_pts; finish]));

% The finish is seen from nowhere: stop, with no route
vgraph = [1 1 0; 1 1 0; 0 0 1];
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, all_pts, start, finish, -1);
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
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, all_pts, start, finish, -1);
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
phantomGoal = [nan nan nan 5];
phantomPoints = [all_pts; finish]; % the real goals are points on the way now
vgraph(5,5) = 1; vgraph(3:4,5) = 1;
cgraph(3:4,5) = 0;
hvec = [hvec 0];
assert(all(isnan(phantomGoal(1:3)))); % the phantom goal is a row of NaN with an ID

% Checking the inputs is on here, since there is no -1 at the end
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, 0*hvec, phantomPoints, start, phantomGoal);
assert(abs(cost-5)<1e-9);
assert(isequaln(route,[start; finish(1,:); phantomGoal]));

% A goal without an ID is still refused
flagWasRefused = false;
try
    fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, 0*hvec, phantomPoints, start, [6 8 0 nan]);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:planPathOnGraph3D:finish');
end
assert(flagWasRefused);

%% BUG case: on a small map, the route goes around a moving box, as on a large one (B028)
fig_num = 90028;
fprintf(1,'Figure: %.0f: BUG case, a moving box on a small map\n',fig_num);

% Below a map of about 0.05 units, the visibility graph once had edges through
% the box, and the route went through it. A factor of a power of 2 changes no digit
mapSizes = 100*[1 2^-11 2^-20];
graphs = cell(1,3);
for ith_size = 1:3
    s = mapSizes(ith_size)/2;
    lastTime = mapSizes(ith_size)/5;
    corners = s*[0.7 0.7; 1.3 0.7; 1.3 1.3; 0.7 1.3];
    clear box
    box.vertices = [corners zeros(4,1) (1:4)'; corners+[0.5*s 0] lastTime*ones(4,1) (1:4)'];
    box = fcn_Timespace_makeFacetsFromVerts(box,-1);
    surfels = fcn_Timespace_makeSurfelsFromFacets(box,-1);
    [points, box] = fcn_Timespace_interpolatePolytopesInTime(box,lastTime/20,-1);
    start  = [s 0 0];
    finish = [repmat([s 2*s],20,1) (1:20)'*lastTime/20];
    graphs{ith_size} = fcn_VGraph_3dGraphGlobal(points(:,1:3),start,finish,surfels,5*s/lastTime,box);

    all_pts = [points(:,1:3) (1:size(points,1))'];
    start  = [start size(points,1)+1]; %#ok<AGROW>
    finish = [finish size(points,1)+1+(1:20)']; %#ok<AGROW>
    [cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'time or z only', -1);
    [cost, route] = fcn_BoundedAStar_planPathOnGraph3D(graphs{ith_size}, cgraph, hvec, all_pts, start, finish, -1);
    assert(abs(cost/lastTime-9/20)<1e-9); % it arrives at time step 9 of 20

    % Follow the route in small steps, seen from the box: it is never inside
    times = linspace(0,route(end,3),5001)';
    seenFromBox = interp1(route(:,3),route(:,1:2),times) - times/lastTime.*[0.5*s 0];
    assert(~any(all(seenFromBox>0.7*s*(1+1e-6) & seenFromBox<1.3*s*(1-1e-6),2)));
end
assert(isequal(graphs{1},graphs{2}));
assert(isequal(graphs{1},graphs{3}));

%% Fail conditions
if 1==0
    %
        % (none yet)
        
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
