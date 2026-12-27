% script_test_fcn_Visibility_3dGraphGlobal

% a basic test of creating 3d visibility graphs

% Revision history
% 2025_08_04 - K. Hayes, kxh1031@psu.edu
% -- first write of script, using
%    % script_test_fcn_Visibility_addObstacle as a starter
% 2025_10_03 - K. Hayes
% -- fixed bug causing assertion failure in DEMO case 1
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - DEMO case 1 runs again: what it called an error is the speed limit
% - TEST case 20001 checks every edge against an independent calculation
%   % (bug B008)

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

%% DEMO case: generate a 3d visibility graph
fig_num = 10001;
titleString = sprintf('DEMO case: generate a 3d visibility graph');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Seen from the top, not all vertices are joined, and that is right: an edge
% needs a later time at its end, and no more speed than the speed limit. Two
% vertices at the same time are never joined. TEST case 20001 checks every edge.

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
vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, dt,(fig_num));

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(vgraph));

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

%% TEST case: every edge agrees with an independent calculation
fig_num = 20001;
titleString = sprintf('TEST case: every edge agrees with an independent calculation');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);

% Three obstacles from a map of 100 by 100, so that rounding errors matter
rng(1);
polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 25],[], ([100 100]), (-1));
polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0.1 0.1 99.9 99.9], (-1));
polytopes = fcn_MapGen_polytopesShrinkEvenly(polytopes, 2.5, (-1));
polytopes = polytopes(1:3);

final_time = 20;
dt = 5;
start  = [0 0.5 0];
finish = [70 20 20];
for max_translation_distance = [0 5] % standing still, then moving
    time_space_polytopes = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(polytopes, max_translation_distance, final_time);
    time_space_polytopes = fcn_BoundedAStar_makeFacetsFromVerts(time_space_polytopes);
    all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(time_space_polytopes);
    [verts, dense_polytopes] = fcn_BoundedAStar_interpolatePolytopesInTime(time_space_polytopes,dt);
    verts = verts(:,1:3);
    for speed_limit = [1 5]
        vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, dense_polytopes, dt, (-1));
        expected = fcn_INTERNAL_visibilityByClipping([verts; start; finish], time_space_polytopes, final_time, speed_limit);
        notSelf = ~eye(size(expected,1));
        assert(any(expected & notSelf,'all')); % the comparison is not empty
        assert(isequal(vgraph==1 & notSelf, expected & notSelf));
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

%% BUG case: no edge enters an obstacle through a corner, at any time (B013)
fig_num = 90013;
fprintf(1,'Figure: %.0f: BUG case, edges that enter a box through a corner\n',fig_num);

% One square box that stands still for 20 seconds, with time steps of 5
box_vertices = [40 40; 60 40; 60 60; 40 60; 40 40];
box_polytope = fcn_MapGen_polytopesFillFieldsFromVertices(struct('vertices',box_vertices));
moving_box = fcn_BoundedAStar_makeTimespacePolyhedrafromPolygons(box_polytope, 0, 20);
moving_box = fcn_BoundedAStar_makeFacetsFromVerts(moving_box);
all_surfels = fcn_BoundedAStar_makeTriangularSurfelsFromFacets(moving_box);
[verts, dense_box] = fcn_BoundedAStar_interpolatePolytopesInTime(moving_box,5);
verts = verts(:,1:3);
finish = [100 50 20];
start_id = size(verts,1)+1;
opposite10 = find(ismember(verts,[60 60 10],'rows'),1);

% From (20,20) at 0, the way to (60,60) at 10 meets the corner (40,40) at
% exactly 5, a time step, and goes on through the inside
vgraph = fcn_Visibility_3dGraphGlobal(verts, [20 20 0], finish, all_surfels, 1000, dense_box, 5, (-1));
assert(vgraph(start_id,opposite10)==0);
assert(vgraph(start_id,find(ismember(verts,[40 40 5],'rows'),1))==1); % up to the corner is allowed

% A start on the corner, at a time between the time steps
vgraph = fcn_Visibility_3dGraphGlobal(verts, [40 40 1.3], finish, all_surfels, 1000, dense_box, 5, (-1));
assert(vgraph(start_id,opposite10)==0);
assert(vgraph(start_id,find(ismember(verts,[60 40 5],'rows'),1))==1); % along a wall is allowed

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

function isVisible = fcn_INTERNAL_visibilityByClipping(points, moving_polytopes, final_time, speed_limit)
% The same answer in another way, without triangles. For each obstacle, the
% edge is seen from the obstacle, which then stands still. The part of the edge
% inside a convex obstacle is found by cutting it at each side.
Npoints = size(points,1);
isVisible = false(Npoints);
for ith = 1:Npoints
    for jth = 1:Npoints
        a = points(ith,:);
        d = points(jth,:) - a;
        if d(3)<=0 || norm(d(1:2))/d(3) >= speed_limit, continue, end
        isBlocked = false;
        for kth = 1:length(moving_polytopes)
            vertices = moving_polytopes(kth).vertices; % first at time 0, then at the final time
            Nsides   = size(vertices,1)/2;
            velocity = (vertices(Nsides+1,1:2) - vertices(1,1:2))/final_time;
            seen_a = a(1:2) - a(3)*velocity;
            seen_d = d(1:2) - d(3)*velocity;
            enters = 0; leaves = 1; % portions of the edge
            corners = vertices(1:Nsides,1:2);
            next    = corners([2:Nsides 1],:);
            normals = [corners(:,2)-next(:,2), next(:,1)-corners(:,1)]; % point inside
            normals = normals./vecnorm(normals,2,2);
            depth_a = sum((seen_a - corners).*normals,2); % depth at the start of the edge
            depth_d = normals*seen_d';                    % change of depth along it
            for side = 1:Nsides
                if abs(depth_d(side))<1e-12
                    if depth_a(side)<=0, leaves = -1; end % beside this side all along
                elseif depth_d(side)>0
                    enters = max(enters, -depth_a(side)/depth_d(side));
                else
                    leaves = min(leaves, -depth_a(side)/depth_d(side));
                end
            end
            % Touching a corner or a side is allowed; going inside is not
            if leaves>enters && min(depth_a + (enters+leaves)/2*depth_d)>1e-7
                isBlocked = true;
            end
        end
        isVisible(ith,jth) = ~isBlocked;
    end
end
end % Ends fcn_INTERNAL_visibilityByClipping
