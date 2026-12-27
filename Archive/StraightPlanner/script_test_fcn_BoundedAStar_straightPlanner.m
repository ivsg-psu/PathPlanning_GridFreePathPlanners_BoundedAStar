% script_test_fcn_BoundedAStar_straightPlanner

% a basic test of straight-line planner algorithm

% Revision history
% 2025_08_05 - K. Hayes, kxh1031@psu.edu
% -- first write of script
% 2025_11_02 - S. Brennan
% -- changed fcn_BoundedAStar_polytopesGenerateAllPtsTable 
%    % to fcn_Visibility_polytopesGenerateAllPtsTable
%    % WARNING: inputs/outputs to this changed slightly. Function needs to 
%    % be rechecked
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In DEMO case 10001
%   % * Calls fcn_VGraph_polytopesGenerateAllPtsTable, the present name
%   % * Leaves the start and finish out of the points table
%   % * Sets obstacle costs, and checks the distances and the cost
% - Added TEST case 20001, five paths with known answers
% - Added TEST case 20002, bad inputs
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added BUG case 90027 (paths along slanted sides, bug B027) and TEST case 20003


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
%% DEMO case: plan a straight line path through a map
fig_num = 10001;
titleString = sprintf('DEMO case: plan a straight line path through a map');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Create polytope field
polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 100],[], ([100 100]), (-1));

% Trim polytopes on edge of boundary
trim_polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0.1 0.1 99.9 99.9], (-1));

% Shrink polytopes to form obstacle field
shrunk_polytopes = fcn_MapGen_polytopesShrinkEvenly(trim_polytopes, 2.5, (-1));

% Get x and y coordinates of each polytope
xvert = [shrunk_polytopes.xv];
yvert = [shrunk_polytopes.yv];
point_tot = length(xvert);

% Create start and finish points
start_xy = [0 50];
finish_xy = [100 50];

% Make the table of all points. The planner wants it without the start and
% finish, which have obstacle ID -1.
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(shrunk_polytopes, start_xy, finish_xy, (-1));
all_pts = all_pts(all_pts(:,4)>0,:);

% Give every obstacle a cost: crossing it is 10 percent harder than free space
shrunk_polytopes = fcn_MapGen_polytopesSetCosts(shrunk_polytopes, 0.1, (-1));

% Call function to plan a straight line path
[cost,distance_in_polys,distance_outside_polys,num_polys_traversed] = ...
    fcn_BoundedAStar_straightPlanner(start,finish,all_pts,shrunk_polytopes,(fig_num));

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(distance_in_polys));
assert(isnumeric(distance_outside_polys));
assert(isnumeric(num_polys_traversed));

% Check variable sizes
Npolys = 100;
assert(isequal(Npolys,length(polytopes)));

% Check variable values
% The inside and outside distances add up to the straight line, and the
% inside distance costs 10 percent more
assert(num_polys_traversed>0);
assert(abs(distance_in_polys + distance_outside_polys - 100)<1e-6);
assert(abs(cost - (100 + 0.1*distance_in_polys))<1e-6);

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

%% TEST case: paths with known answers through, beside and along one obstacle
fig_num = 20001;
titleString = sprintf('TEST case: paths with known answers through, beside and along one obstacle');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% All paths go from (0,50) to (100,50). Each row of testCases holds the
% obstacle's vertices, the distance inside it, and how many are traversed
testCases = {...
    [40 45; 60 45; 60 70; 40 70; 40 45], 20, 1; ... % box in the way
    [50 40; 60 50; 50 60; 40 50; 50 40], 20, 1; ... % diamond, crossed corner to corner
    [40 50; 60 50; 60 70; 40 70; 40 50],  0, 0; ... % box, path along its lower side
    [50 50; 60 60; 50 70; 40 60; 50 50],  0, 0; ... % diamond, path touches one corner
    [40 60; 60 60; 60 80; 40 80; 40 60],  0, 0};    % box beside the path

for ith_case = 1:size(testCases,1)
    clear obstacle
    obstacle.vertices = testCases{ith_case,1};
    obstacle = fcn_MapGen_polytopesFillFieldsFromVertices(obstacle);
    obstacle.cost = 0.1;

    [all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(obstacle, [0 50], [100 50], (-1));
    all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish

    [cost,distance_in_polys,distance_outside_polys,num_polys_traversed] = ...
        fcn_BoundedAStar_straightPlanner(start,finish,all_pts,obstacle,(-1));

    % Check variable values
    assert(abs(distance_in_polys - testCases{ith_case,2})<1e-6);
    assert(abs(distance_outside_polys - (100-testCases{ith_case,2}))<1e-6);
    assert(abs(cost - (100+0.1*testCases{ith_case,2}))<1e-6);
    assert(isequal(num_polys_traversed, testCases{ith_case,3}));
end

%% TEST case: bad inputs are refused
fig_num = 20002;
titleString = sprintf('TEST case: bad inputs are refused');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

goodRow = [0 50 1 -1 1];
badRows = {[0 50], 'text', [0 NaN 1 -1 1]}; % too few columns, not numbers, NaN
for ith_input = 1:3
    for ith_bad = 1:length(badRows)
        inputs = {goodRow, goodRow, goodRow}; % start, finish, all_pts
        inputs{ith_input} = badRows{ith_bad};
        flagWasRefused = false;
        try
            fcn_BoundedAStar_straightPlanner(inputs{1},inputs{2},inputs{3},struct);
        catch ME
            flagWasRefused = startsWith(ME.identifier,'BoundedAStar:straightPlanner:');
        end
        assert(flagWasRefused);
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

%% BUG

%% BUG case: paths along slanted sides are not inside (B027)
fig_num = 90027;
fprintf(1,'Figure: %.0f: BUG case, paths along slanted sides\n',fig_num);

% 500 obstacles with corners on a circle, each with a path along its first side.
% With rounding errors, some paths stopped with an error, and some counted the
% side as inside
rng(27);
for ith_test = 1:500
    angles = 2*pi*((1:5)' + 0.8*rand(5,1))/5;
    corners = 100*rand(1,2) + (5+30*rand)*[cos(angles) sin(angles)];
    clear obstacle
    obstacle.vertices = corners([1:end 1],:);
    obstacle = fcn_MapGen_polytopesFillFieldsFromVertices(obstacle);
    obstacle.cost = 0.4;
    alongSide = (corners(2,:)-corners(1,:))/norm(corners(2,:)-corners(1,:));
    start  = [corners(1,:)-90*alongSide 1 -1 1];
    finish = [corners(2,:)+90*alongSide 2 -1 1];
    [cost,distance_in_polys,~,num_polys_traversed] = ...
        fcn_BoundedAStar_straightPlanner(start,finish,zeros(0,5),obstacle,(-1));
    assert(isequal(0,distance_in_polys));
    assert(isequal(0,num_polys_traversed));
    assert(abs(cost-norm(finish(1:2)-start(1:2)))<1e-9);
end

%% TEST case: in and out twice, and a start inside
fig_num = 20003;
fprintf(1,'Figure: %.0f: TEST case, in and out twice, and a start inside\n',fig_num);

% An obstacle shaped like a U, with arms from x = 0 to 10 and from 30 to 40
clear obstacle
obstacle.vertices = [0 0; 40 0; 40 30; 30 30; 30 10; 10 10; 10 30; 0 30; 0 0];
obstacle = fcn_MapGen_polytopesFillFieldsFromVertices(obstacle, 1); % 1: corners may point inward
obstacle.cost = 0.5;
testCases = {
    [-10 20], [50 20], 20 % through both arms, 10 each
    [-10  5], [50  5], 40 % through the bottom
    [-10 30], [50 30],  0 % along the ends of both arms
    [  5 20], [50 20], 15 % the start is inside the first arm
    };
for ith_case = 1:size(testCases,1)
    start  = [testCases{ith_case,1} 1 -1 1];
    finish = [testCases{ith_case,2} 2 -1 1];
    [cost,distance_in_polys,distance_outside_polys] = ...
        fcn_BoundedAStar_straightPlanner(start,finish,zeros(0,5),obstacle,(-1));
    expected = testCases{ith_case,3};
    fullLength = norm(finish(1:2)-start(1:2));
    assert(abs(distance_in_polys-expected)<1e-9);
    assert(abs(distance_outside_polys-(fullLength-expected))<1e-9);
    assert(abs(cost-(fullLength+0.5*expected))<1e-9);
end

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