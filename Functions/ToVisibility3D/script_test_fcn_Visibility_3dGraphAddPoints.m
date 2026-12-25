% script_test_fcn_Visibility_3dGraphAddPoints

% a basic test of adding points to 3d visibility graphs

% Revision history
% 2025_08_04 - K. Hayes, kxh1031@psu.edu
% -- first write of script, using
%    % script_test_fcn_Visibility_addObstacle as a starter
% 2025_08_05 - K. Hayes 
% -- moved plotting into fcn_Visibility_3dGraphAddPoints
% 2025_10_03 - K. Hayes
% -- fixed bug with failed assertions in DEMO case 1
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added BUG case 90011: two added points that see each other (bug B011)
% - Added TEST case 20001 (the same graph as fcn_Visibility_3dGraphGlobal) and
%   % BUG case 90012 (edges through the inside of an obstacle, bug B012)
% - Gives the obstacles as the new last input

% TO DO:
% -- set up fast mode tests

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
%% DEMO case: add new points to the map
fig_num = 10001;
titleString = sprintf('DEMO case: add a new points to the map');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% NOTE: basic structure of this demo lifted from
% script_study_3d_polytope_multiple

% Create polytope field
polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 25],[], ([100 100]), (-1));

% Trim polytopes on edge of boundary
trim_polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0.1 0.1 99.9 99.9], (-1));

% Shrink polytopes to form obstacle field
shrunk_polytopes = fcn_MapGen_polytopesShrinkEvenly(trim_polytopes, 2.5, (-1));

% Make obstacles in timespace from 2d polytopes
max_translation_distance = 5;
final_time = 20;
time_space_polytopes = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(shrunk_polytopes, max_translation_distance, final_time);
time_space_polytopes = fcn_BoundedAStar_makeFacetsFromVerts(time_space_polytopes);

% Make surfels from timespace polytopes
all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(time_space_polytopes);

% Interpolate vertices in time to form 3d obstacles
start = [0 0.5 0];
finish = [0.7 0.2 20]; % moving finish
dt = 5;

[verts, time_space_polytopes] = fcn_BoundedAStar_interpolatePolytopesInTime(time_space_polytopes,dt);

% Recover vertices of polytopes in x,y,t + store all_pts 
verts = verts(:,1:3);
all_pts = [verts; start; finish];

% Form vgraph
speed_limit = 1;
vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, dt,(-1));

% Add new points to map
new_pts = [80 40 10; 50 15 0];
new_vgraph = fcn_Visibility_3dGraphAddPoints(verts, start, finish, all_surfels, speed_limit, new_pts, vgraph, (fig_num), (time_space_polytopes));

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(new_vgraph));

% Check variable sizes
Npolys = length(shrunk_polytopes);
assert(isequal(Npolys,length(time_space_polytopes))); 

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

%% TEST case: adding points later gives the same graph as having them from the start
fig_num = 20001;
titleString = sprintf('TEST case: adding points later gives the same graph as having them from the start');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);

rng(1);
polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 25],[], ([100 100]), (-1));
polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0.1 0.1 99.9 99.9], (-1));
polytopes = fcn_MapGen_polytopesShrinkEvenly(polytopes, 2.5, (-1));
polytopes = polytopes(1:3);
start  = [0 0.5 0];
finish = [70 20 20];
for max_translation_distance = [0 5] % standing still, then moving
    time_space_polytopes = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(polytopes, max_translation_distance, 20);
    time_space_polytopes = fcn_BoundedAStar_makeFacetsFromVerts(time_space_polytopes);
    all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(time_space_polytopes);
    [verts, time_space_polytopes] = fcn_BoundedAStar_interpolatePolytopesInTime(time_space_polytopes,5);
    verts = verts(:,1:3);
    % Two points in free space, and four at corners of obstacles
    new_pts = [80 40 10; 50 15 0; verts([1 12 40 61],:)];
    for speed_limit = [5 1000]
        old_vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, 5, (-1));
        new_vgraph = fcn_Visibility_3dGraphAddPoints(verts, start, finish, all_surfels, speed_limit, new_pts, old_vgraph, (-1), (time_space_polytopes));
        % The points are in the same order when they are given as more finish points
        expected = fcn_Visibility_3dGraphGlobal(verts, start, [finish; new_pts], all_surfels, speed_limit, time_space_polytopes, 5, (-1));
        assert(isequal(new_vgraph,expected));
    end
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

%% Compare speeds of pre-calculation versus post-calculation versus a fast variant
fig_num = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',fig_num);
figure(fig_num);
close(fig_num);

% map_name = "HST 1 100 SQT 0 1 0 1 SMV 0.01 0.001 1e-6 1111";
% plot_flag = 1; 
% disp_name = 0; 
% 
% line_style = 'r-';
% line_width = 2;
% 
% Niterations = 10;
% 
% % Do calculation without pre-calculation
% tic;
% for ith_test = 1:Niterations
%     % Call the function
%     [polytopes, h_fig] = fcn_MapGen_generatePolysFromName(map_name, plot_flag, disp_name, ([]), (line_style), (line_width));
% end
% slow_method = toc;
% 
% % Do calculation with pre-calculation, FAST_MODE on
% tic;
% for ith_test = 1:Niterations
%     % Call the function
%     [polytopes, h_fig] = fcn_MapGen_generatePolysFromName(map_name, plot_flag, disp_name, (-1), (line_style), (line_width));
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

%% BUG case: two added points that see each other (B011)
fig_num = 90011;
fprintf(1,'Figure: %.0f: BUG case, two added points that see each other\n',fig_num);

% One square box that stands still for 20 seconds
box_vertices = [40 40; 60 40; 60 60; 40 60; 40 40];
box_polytope = fcn_MapGen_polytopesFillFieldsFromVertices(struct('vertices',box_vertices));
moving_box = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(box_polytope, 0, 20);
moving_box = fcn_BoundedAStar_makeFacetsFromVerts(moving_box);
all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(moving_box);
[old_verts, dense_box] = fcn_BoundedAStar_interpolatePolytopesInTime(moving_box,5);
old_verts = old_verts(:,1:3);
start  = [0 50 0];
finish = [100 50 20];
speed_limit = 1000;
old_vgraph = fcn_Visibility_3dGraphGlobal(old_verts, start, finish, all_surfels, speed_limit, dense_box, 5, (-1));

% Both points are left of the box, one a second after the other
new_pts = [10 50 1; 10 20 2];
new_vgraph = fcn_Visibility_3dGraphAddPoints(old_verts, start, finish, all_surfels, speed_limit, new_pts, old_vgraph, (-1), (dense_box));

Nold = size(old_vgraph,1);
assert(isequal(size(new_vgraph),[Nold+2 Nold+2]));
assert(new_vgraph(Nold+1,Nold+2)==1);        % they see each other ...
assert(new_vgraph(Nold+2,Nold+1)==0);        % ... but nothing goes back in time
finish_id = size(old_verts,1)+2;
assert(new_vgraph(Nold+1,finish_id)==0);     % the box hides the finish from the first
assert(new_vgraph(Nold+2,finish_id)==1);     % the second sees it, past the box

%% BUG case: no edge goes through the inside of an obstacle (B012)
fig_num = 90012;
fprintf(1,'Figure: %.0f: BUG case, edges through the inside of a box\n',fig_num);

% The same standing box as above, from (40,40) to (60,60)
box_vertices = [40 40; 60 40; 60 60; 40 60; 40 40];
box_polytope = fcn_MapGen_polytopesFillFieldsFromVertices(struct('vertices',box_vertices));
moving_box = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(box_polytope, 0, 20);
moving_box = fcn_BoundedAStar_makeFacetsFromVerts(moving_box);
all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(moving_box);
[old_verts, dense_box] = fcn_BoundedAStar_interpolatePolytopesInTime(moving_box,5);
old_verts = old_verts(:,1:3);
start  = [0 50 0];
finish = [100 50 20];
speed_limit = 1000;
old_vgraph = fcn_Visibility_3dGraphGlobal(old_verts, start, finish, all_surfels, speed_limit, dense_box, 5, (-1));

new_pts = [
    40 40 0       % 1: a corner of the box
    40 40 1.3     % 2: the same corner, at a time between the time steps
    20 20 0       % 3: outside, on the line through two opposite corners
    60 60 7.1];   % 4: the opposite corner, between the time steps
new_vgraph = fcn_Visibility_3dGraphAddPoints(old_verts, start, finish, all_surfels, speed_limit, new_pts, old_vgraph, (-1), (dense_box));

new_ids    = size(old_vgraph,1) + (1:4);
opposite5  = find(ismember(old_verts,[60 60 5],'rows'),1);
opposite10 = find(ismember(old_verts,[60 60 10],'rows'),1);
beside5    = find(ismember(old_verts,[60 40 5],'rows'),1);
assert(new_vgraph(new_ids(1),opposite5)==0);   % along the diagonal, inside
assert(new_vgraph(new_ids(2),opposite5)==0);
assert(new_vgraph(new_ids(1),new_ids(4))==0);  % the same, between two added points
assert(new_vgraph(new_ids(3),opposite10)==0);  % enters through the corner, at time 5
assert(new_vgraph(new_ids(1),beside5)==1);     % along a wall is allowed
assert(new_vgraph(new_ids(3),new_ids(2))==1);  % up to the corner is allowed

% The older call, without the obstacles, still works, but warns
lastwarn('');
old_style_vgraph = fcn_Visibility_3dGraphAddPoints(old_verts, start, finish, all_surfels, speed_limit, new_pts, old_vgraph, (-1));
[~, warningID] = lastwarn;
assert(strcmp(warningID,'BoundedAStar:Visibility3dGraphAddPoints:noPolytopes'));
assert(isequal(size(old_style_vgraph),size(new_vgraph)));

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