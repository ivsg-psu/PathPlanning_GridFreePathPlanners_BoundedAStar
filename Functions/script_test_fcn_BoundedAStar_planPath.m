% script_test_fcn_BoundedAStar_planPath
% a basic test of a Bounded A Star planner functionality

% Revision history
% 2025_07_25 - K. Hayes, kxh1031@psu.edu
% -- first write of script, code taken from example originally in
%    fcn_algorithm_bound_Astar
% 2025_08_18 - K. Hayes
% -- updated script formatting 
% -- changed all_pts generation to fcn
% 2025_10_22 - K. Hayes
% -- fixed bug with start and finish points being incorrectly passed
%    into fcn
% -- fixed bug causing length assertion failure in demo case 1
% 2025_11_02 - S. Brennan
% -- changed fcn_BoundedAStar_polytopesGenerateAllPtsTable 
%    % to fcn_Visibility_polytopesGenerateAllPtsTable
%    % WARNING: inputs/outputs to this changed slightly. Function needs to 
%    % be rechecked
% 2025_11_13 - S. Brennan
% -- fixed file naming error
%    % * from fcn_BoundedAStar_AstarBounded
%    % * to fcn_BoundedAStar_AStarBounded
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In DEMO case 10001
%   % * The points table now leaves out the start and finish rows, as the
%   %   % planner's header asks (bug B001)
%   % * Added checks that the route crosses no obstacle, and that its cost
%   %   % is longer than the straight line
% - Added TEST case 20001, a route around one box with a known length
% - Added TEST case 20002, "straight through" and "through or around" (B002)
% - Added TEST case 20003, bad inputs
% - Replaced the FAST mode cases, which tested the Laps library, with cases
%   % that test this function
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from script_test_fcn_BoundedAStar_AStarBounded,
%   % so that the name starts with a verb, as the IVSG template asks
% - Added a TEST case: the old name still works and gives the same answer
% - Added a TEST case: options by name and by position give the same answer
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added TEST case 20093: the five old names of functions that live in the
%   % PlannerTools library now still work
% - Added BUG case 90025 (a plot when there is no route, bug B025)
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - TEST case 20093 tests the old name of the straight planner, too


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

%% DEMO case: plan a path through a specified field of polytope obstacles
fig_num = 10001;
titleString = sprintf('DEMO case: plan a path through a specified field of polytope obstacles');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Load map from name
map_name = "HST 1 100 SQT 0 1 0 1 SMV 0.04 0.008 1e-6 1111";
plot_flag = 0; disp_name = 0;
[polytopes,fig]=fcn_MapGen_generatePolysFromName(map_name,plot_flag,disp_name);

% Specify start and finish point locations and IDs
start = [0 0.5];
finish = [1 0.5];


% Make the table of all points, with point IDs, obstacle IDs and
% beginning/end flags. The planner wants the table without the start and
% finish, which have obstacle ID -1.
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, start(1:2), finish(1:2), -1);
all_pts = all_pts(all_pts(:,4)>0,:);

% Create set of bound_pts
bound_pts = all_pts;

% Set planner mode and call path planner
planner_mode = 'legacy';
ellipse_polytopes = [];

[cost,route] = fcn_BoundedAStar_planPath(start,finish,polytopes,all_pts,bound_pts,planner_mode,(ellipse_polytopes),(fig_num));
disp(['Path Cost: ' num2str(cost)])

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(route));

% Check variable sizes
Npoints = 9;
assert(isequal(Npoints,size(route,1)));

% Check variable values
% The route goes around the obstacles, so it is longer than a straight line
assert(isequal(0,fcn_INTERNAL_countObstaclesCrossed(route, polytopes)));
assert(cost > 1);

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

%% TEST case: shortest route around one box, with a known length
fig_num = 20001;
titleString = sprintf('TEST case: shortest route around one box, with a known length');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% One box between start and finish. Its lower edge (y = 45) is nearer to the
% straight line (y = 50) than its upper edge (y = 70), so the shortest route
% goes under it, through the corners (40,45) and (60,45).
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);

[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish

[cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'legacy',([]),(fig_num));

% Check variable sizes
assert(isequal([4 5],size(route)));

% Check variable values
expectedXY = [0 50; 40 45; 60 45; 100 50];
expectedCost = 2*sqrt(40^2+5^2) + 20;
assert(max(abs(route(:,1:2)-expectedXY),[],'all')<1e-6);
assert(abs(cost-expectedCost)<1e-6);

%% TEST case: the modes that may go through one box, with known answers
fig_num = 20002;
titleString = sprintf('TEST case: the modes that may go through one box, with known answers');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% The same box as in case 20001. Going around costs 100.6226. Going through
% costs 100 plus the box's cost times the 20 units inside it.
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
costAround = 2*sqrt(40^2+5^2) + 20;

[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish

% Cheap to cross (cost 0.01): both modes go straight through
box.cost = 0.01;
[cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'straight through',([]),(-1));
assert(abs(cost-100.2)<1e-6);
assert(isequal(2,size(route,1)));
[cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'through or around',([]),(-1));
assert(abs(cost-100.2)<1e-6);
assert(isequal(2,size(route,1)));

% Expensive to cross (cost 0.5): "through or around" goes around
box.cost = 0.5;
[cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'straight through',([]),(-1));
assert(abs(cost-110)<1e-6);
assert(isequal(2,size(route,1)));
[cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'through or around',([]),(-1));
assert(abs(cost-costAround)<1e-6);
assert(isequal(4,size(route,1)));

%% TEST case: bad inputs are refused
fig_num = 20003;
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
            fcn_BoundedAStar_planPath(inputs{1},inputs{2},struct,inputs{3},goodRow,'legacy');
        catch ME
            flagWasRefused = startsWith(ME.identifier,'BoundedAStar:planPath:');
        end
        assert(flagWasRefused);
    end
end



%% TEST case: the old name still works, and warns
fig_num = 20091;
fprintf(1,'Figure %.0f: TEST case: the old name still works, and warns\n',fig_num);

clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish
inputs = {start,finish,box,all_pts,all_pts,'legacy',[],-1};
newAnswers = cell(1,2); oldAnswers = newAnswers;
[newAnswers{:}] = fcn_BoundedAStar_planPath(inputs{:});

clear fcn_BoundedAStar_AStarBounded % it warns only at its first use
lastwarn('');
[oldAnswers{:}] = fcn_BoundedAStar_AStarBounded(inputs{:});
[~,warningName] = lastwarn;

assert(isequaln(newAnswers,oldAnswers));
assert(strcmp(warningName,'BoundedAStar:renamedFunction'));

%% TEST case: options by name and by position give the same answer
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: options by name and by position give the same answer\n',fig_num);

clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish
inputs = {start,finish,box,all_pts,all_pts,'legacy'};
firstOption = box;

answers = cell(3,2);
[answers{1,:}] = fcn_BoundedAStar_planPath(inputs{:},firstOption,-1);
[answers{2,:}] = fcn_BoundedAStar_planPath(inputs{:},EllipsePolytopes=firstOption,FigNum=-1);
[answers{3,:}] = fcn_BoundedAStar_planPath(inputs{:},EllipsePolytopes=firstOption,FigNum=[]);
assert(~isempty(answers{1,1}));
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));

% A figure number given by name opens that figure, as by position
close all;
fcn_BoundedAStar_planPath(inputs{:},FigNum=fig_num);
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% The same option in both forms at once is refused
flagWasRefused = false;
try
    fcn_BoundedAStar_planPath(inputs{:},firstOption,fig_num,FigNum=fig_num);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:planPath:optionGivenTwice');
end
assert(flagWasRefused);

%% TEST case: old names of functions in the PlannerTools library still work
fig_num = 20093;
fprintf(1,'Figure %.0f: TEST case: old names of functions in the PlannerTools library still work\n',fig_num);

% One box on the straight line from start to finish
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish
[~,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'legacy',[],-1);
[~,~,D,di,~,num_int,xiP,yiP,xiQ,yiQ,xjP,yjP] = fcn_VGraph_clearAndBlockedPoints(box,start,finish);

% Old name, name in PlannerTools, inputs, number of outputs
cases = {
    'fcn_BoundedAStar_checkReachability','fcn_PlannerTools_checkReachability',{[1 1 0; 0 1 1; 0 0 1],1,3},3
    'fcn_BoundedAStar_calculatePointToLineDistSquared','fcn_PlannerTools_calculatePointToLineDistSquared',{[1 3; 2 -2],[0 0],[4 0]},2
    'fcn_BoundedAStar_polytopesNearLine','fcn_PlannerTools_polytopesNearLine',{start,finish,box},1
    'fcn_BoundedAStar_countObstaclesInPath','fcn_PlannerTools_countObstaclesInPath',{route},2
    'fcn_Visibility_linePolytopeIntersections','fcn_PlannerTools_linePolytopeIntersections',{xiP,yiP,xiQ,yiQ,xjP,yjP,D,di,num_int,box},1
    'fcn_BoundedAStar_straightPlanner','fcn_PlannerTools_planStraightPath',{start,finish,all_pts,setfield(box,'cost',0.5),-1},4}; %#ok<SFLD>
oldAnswers = cell(size(cases,1),1);
for ith_case = 1:size(cases,1)
    oldAnswers{ith_case} = cell(1,cases{ith_case,4}); newAnswers = oldAnswers{ith_case};
    clear(cases{ith_case,1}) % it warns only at its first use
    lastwarn('');
    [oldAnswers{ith_case}{:}] = feval(cases{ith_case,1},cases{ith_case,3}{:});
    [~,warningName] = lastwarn;
    [newAnswers{:}] = feval(cases{ith_case,2},cases{ith_case,3}{:});
    assert(isequaln(newAnswers,oldAnswers{ith_case}));
    assert(strcmp(warningName,'BoundedAStar:renamedFunction'));
end

% Known answers
assert(isequal({1,2},oldAnswers{1}(1:2))); % point 3 is reached, in 2 steps
assert(max(abs(oldAnswers{2}{1}-[9; 4]))<1e-9); % 3 and 2 away, squared
assert(isscalar(oldAnswers{3}{1})); % the box is near the line
assert(isequal({0,1},oldAnswers{4})); % along an edge counts as through
assert(max(abs(sortrows(oldAnswers{5}{1}.points)-[40 50; 60 50]),[],'all')<1e-9);
assert(max(abs([oldAnswers{6}{:}]-[110 20 80 1]))<1e-9); % 20 of 100 inside, at 1.5 times the cost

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
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish

[cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'legacy',([]),([]));

% Check variable values
assert(isequal([4 5],size(route)));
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
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish

[cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'legacy',([]),(-1));

% Check variable values
assert(isequal([4 5],size(route)));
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
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish

Niterations = 10;

% Do calculation in normal mode
tic;
for ith_test = 1:Niterations
    [cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'legacy',([]),([]));
end
slow_method = toc;

% Do calculation with FAST_MODE on
tic;
for ith_test = 1:Niterations
    [cost,route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,all_pts,'legacy',([]),(-1));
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

%% BUG 

%% BUG case: a plot when there is no route (B025)
fig_num = 90025;
fprintf(1,'Figure: %.0f: BUG case, a plot when there is no route\n',fig_num);

% A box stands on the straight line, and the planner may use none of its
% corners, so there is no route. The plot of it stopped with an error
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish
noPoints = zeros(0,5);
[cost, route] = fcn_BoundedAStar_planPath(start,finish,box,all_pts,noPoints,'legacy',FigNum=fig_num);
assert(isinf(cost));
assert(isempty(route));
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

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

%% fcn_INTERNAL_countObstaclesCrossed
function Ncrossed = fcn_INTERNAL_countObstaclesCrossed(route, polytopes)
% Counts the obstacles that the route passes through. Each piece of the route
% is sampled at 2001 points; an obstacle counts when more than 5 samples of one
% piece lie strictly inside it. Touching a corner or an edge does not count.
Ncrossed = 0;
fractions = linspace(0,1,2001)';
for ith_poly = 1:length(polytopes)
    flagIsCrossed = false;
    for ith_piece = 1:size(route,1)-1
        pieceX = route(ith_piece,1) + fractions*(route(ith_piece+1,1)-route(ith_piece,1));
        pieceY = route(ith_piece,2) + fractions*(route(ith_piece+1,2)-route(ith_piece,2));
        [flagsIn,flagsOn] = inpolygon(pieceX, pieceY, polytopes(ith_poly).xv, polytopes(ith_poly).yv);
        flagIsCrossed = flagIsCrossed || sum(flagsIn & ~flagsOn)>5;
    end
    Ncrossed = Ncrossed + flagIsCrossed;
end
end % Ends fcn_INTERNAL_countObstaclesCrossed
