% script_test_fcn_BoundedAStar_animateTimespacePathPlan

% tests fcn_BoundedAStar_animateTimespacePathPlan

% Revision history
% 2025_08_25 - K. Hayes, kxh1031@psu.edu
% -- first write of script, using
% script_test_fcn_Visibility_3dGraphGlobal as a starter
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B024: this script never ran. It used variables that were not made,
%   % and checked numbers of another script. It plans a route now, and counts
%   % the frames of the GIF, which goes to a temporary folder
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls the graph planners by their new names (IVSG template)

% TO DO:
% (none)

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
%% DEMO case: plan a route past a moving wall, and animate it
fig_num = 10001;
titleString = sprintf('DEMO case: plan a route past a moving wall, and animate it');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);

% The wall, one row per corner: x, y, time and corner number. It moves up by
% 2 from time 0 to time 10
verts = [4 0 0 1; 4 4 0 2; 5 4 0 3; 5 0 0 4; 4 2 10 1; 4 6 10 2; 5 6 10 3; 5 2 10 4];
clear time_space_polytopes
time_space_polytopes(1).vertices = verts;
time_space_polytopes = fcn_BoundedAStar_makeFacetsFromVerts(time_space_polytopes);
all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(time_space_polytopes);

start  = [0 3 0];  % x, y and time
finish = [9 3 10];
dt = 2;            % the time between two frames
[verts, time_space_polytopes] = fcn_BoundedAStar_interpolatePolytopesInTime(time_space_polytopes,dt);
verts = verts(:,1:3);

% The visibility graph, the costs, and the route
speed_limit = 3;
vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, dt, (-1));
num_verts = size(verts,1);
verts_with_ids  = [verts (1:num_verts)'];
start_with_ids  = [start num_verts+1];
finish_with_ids = [finish num_verts+2];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(verts_with_ids, start_with_ids, finish_with_ids, 'xyz or xyt');
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, verts_with_ids, start_with_ids, finish_with_ids);
route_dense = fcn_BoundedAStar_interpolateRouteInTime(route,dt);

% For automatic testing only: the GIF file goes to a temporary folder
testFolder = tempname; mkdir(testFolder); oldFolder = cd(testFolder);
goBack = onCleanup(@() cd(oldFolder));

% Create the animation: x from -1 to 10, y from -1 to 8
fcn_BoundedAStar_animateTimespacePathPlan(start, finish, time_space_polytopes, route_dense, dt, [-1 10], [-1 8]);

% Check variable types
assert(isnumeric(route_dense));

% Check variable sizes: one frame for each time from 0 to 10
assert(isequal((0:dt:10)',route_dense(:,3)));
assert(isequal(size(route_dense,1),length(imfinfo('timespace_animation.gif'))));

% Check variable values: the wall is in the way, so the route has a corner
assert(size(route,1)>2);
assert(cost > norm(finish-start));

clear goBack % back to the folder from before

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

%% TEST case: a known route, three frames
fig_num = 20001;
fprintf(1,'Figure %.0f: TEST case: a known route, three frames\n',fig_num);

% A box that stands still, and a straight route beside it
corners = [4 4 1; 4 6 2; 6 6 3; 6 4 4]; % x, y and corner number
clear time_space_polytopes
time_space_polytopes(1).dense_vertices = [];
for thisTime = 0:5:10
    time_space_polytopes(1).dense_vertices = [time_space_polytopes(1).dense_vertices; ...
        corners(:,1:2) thisTime*ones(4,1) corners(:,3)];
end
route_dense = [0 0 0 1; 5 0 5 1; 10 0 10 1];

testFolder = tempname; mkdir(testFolder); oldFolder = cd(testFolder);
goBack = onCleanup(@() cd(oldFolder));
fcn_BoundedAStar_animateTimespacePathPlan(route_dense(1,1:3), route_dense(3,1:3), time_space_polytopes, route_dense, 5, [-1 11], [-1 11]);

% Three frames, and they differ, because the vehicle moves
[frames,colorMap] = imread('timespace_animation.gif','Frames','all');
assert(isequal(3,size(frames,4)));
assert(~isempty(colorMap));
assert(~isequal(frames(:,:,1,1),frames(:,:,1,2)));
assert(~isequal(frames(:,:,1,2),frames(:,:,1,3)));
clear goBack

%% TEST case: too few inputs are refused
fig_num = 20002;
fprintf(1,'Figure %.0f: TEST case: too few inputs are refused\n',fig_num);

flagWasRefused = false;
try
    fcn_BoundedAStar_animateTimespacePathPlan([0 0 0], [1 1 1], struct);
catch ME
    flagWasRefused = strcmp(ME.identifier,'MATLAB:narginchk:notEnoughInputs');
end
assert(flagWasRefused);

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

% (none: the function always draws, since drawing is its purpose)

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

%% BUG

%% Fail conditions
if 1==0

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