% script_test_fcn_BoundedAStar_planPathThroughPolytopes
% a basic test of a Bounded A Star planner setup function

% Revision history
% 2025_07_25 - K. Hayes, kaeleahayes@psu.edu
% -- first write of script, code taken from example originally in
%    fcn_algorithm_setup_bound_Astar_for_tiled_polytopes
% 2025_10_22 - K. Hayes
% 2025_11_13 - S. Brennan, sbrennan@psu.edu
% - fixed file name error:
%    % * from fcn_BoundedAStar_AstarBoundedSetupForTiledPolytopes
%    % * to fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes
% - variable name cleaning:
%    % from fig_num to figNum
%    % from planner_mode to plannerMode
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed this file (Astar to AStar) to match its function, so that
%   % script_test_all_functions runs it
% - In DEMO case 10001
%   % * Added checks that the route crosses no obstacle, and that its cost
%   %   % is longer than the straight line (bug B001)
% - Added TEST case 20001, a route around one box with a known length
% - Added TEST case 20002, a clear straight route beside one box
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Removed commented-out tests that were left from the Laps library
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from script_test_fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes,
%   % so that the name starts with a verb, as the IVSG template asks
% - Added a TEST case: the old name still works and gives the same answer
% - Added a TEST case: options by name and by position give the same answer
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added BUG case 90025 (a plot without a route, bug B025), and a TEST case
%   % where wrong inputs are refused
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added TEST case 20094: a box with its corners listed clockwise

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
figNum = 10001;
titleString = sprintf('DEMO case: plan a path through a specified field of polytope obstacles');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figure(figNum); clf;

% Use tiling to generate polytopes
fullyTiledPolytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 100], ([]), ([100 100]), -1);

% Trim polytopes along edge
trimmedPolytopes = fcn_MapGen_polytopesDeleteByAABB( fullyTiledPolytopes, [0 0 100 100], (-1));

% Shrink polytopes to form obstacles
polytopes = fcn_MapGen_polytopesShrinkEvenly(trimmedPolytopes, 2.5, (-1));

% Set start and end points
startXY  = [0 50];
finishXY = [100 50];

% Set up and find path
plannerMode = 'legacy';
bounds = [];

[route,cost,err] = fcn_BoundedAStar_planPathThroughPolytopes(polytopes, startXY, finishXY, plannerMode, (bounds), (figNum));
disp(['Path Cost: ' num2str(cost)])

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(route));

% Check variable sizes
Npoints = 8;
assert(isequal(Npoints,size(route,1)));

% Check variable values
% The route goes around the obstacles, so it is longer than a straight line
assert(isequal(0,fcn_INTERNAL_countObstaclesCrossed(route, polytopes)));
assert(cost > 100);

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),figNum));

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
figNum = 20001;
titleString = sprintf('TEST case: shortest route around one box, with a known length');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figure(figNum); clf;

% One box between start and finish. Its lower edge (y = 45) is nearer to the
% straight line (y = 50) than its upper edge (y = 70), so the shortest route
% goes under it, through the corners (40,45) and (60,45).
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);

[route,cost,err] = fcn_BoundedAStar_planPathThroughPolytopes(box, [0 50], [100 50], 'legacy', ([]), (figNum));

% Check variable sizes
assert(isequal([4 5],size(route)));

% Check variable values
expectedXY = [0 50; 40 45; 60 45; 100 50];
expectedCost = 2*sqrt(40^2+5^2) + 20;
assert(max(abs(route(:,1:2)-expectedXY),[],'all')<1e-6);
assert(abs(cost-expectedCost)<1e-6);
assert(~any(err)); % Neither the start nor the finish is inside the box

%% TEST case: clear straight route beside one box
figNum = 20002;
titleString = sprintf('TEST case: clear straight route beside one box');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figure(figNum); clf;

% The box is above the straight line, so nothing is in the way
clear box
box.vertices = [40 60; 60 60; 60 80; 40 80; 40 60];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);

[route,cost,err] = fcn_BoundedAStar_planPathThroughPolytopes(box, [0 50], [100 50], 'legacy', ([]), (figNum));

% Check variable sizes
assert(isequal([2 5],size(route)));

% Check variable values
assert(max(abs(route(:,1:2)-[0 50; 100 50]),[],'all')<1e-6);
assert(abs(cost-100)<1e-6);
assert(~any(err));



%% TEST case: the old name still works, and warns
fig_num = 20091;
fprintf(1,'Figure %.0f: TEST case: the old name still works, and warns\n',fig_num);

clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
inputs = {box, [0 50], [100 50], 'legacy'};
newAnswers = cell(1,3); oldAnswers = newAnswers;
[newAnswers{:}] = fcn_BoundedAStar_planPathThroughPolytopes(inputs{:});

clear fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes % it warns only at its first use
lastwarn('');
[oldAnswers{:}] = fcn_BoundedAStar_AStarBoundedSetupForTiledPolytopes(inputs{:});
[~,warningName] = lastwarn;

assert(isequaln(newAnswers,oldAnswers));
assert(strcmp(warningName,'BoundedAStar:renamedFunction'));

%% TEST case: options by name and by position give the same answer
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: options by name and by position give the same answer\n',fig_num);

clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
inputs = {box,[0 50],[100 50],'legacy'};
% These bounds leave only the way over the box
firstOption = [0 46; 100 46; 100 90; 0 90];

answers = cell(3,3);
[answers{1,:}] = fcn_BoundedAStar_planPathThroughPolytopes(inputs{:},firstOption,-1);
[answers{2,:}] = fcn_BoundedAStar_planPathThroughPolytopes(inputs{:},Bounds=firstOption,FigNum=-1);
[answers{3,:}] = fcn_BoundedAStar_planPathThroughPolytopes(inputs{:},Bounds=firstOption,FigNum=[]);
assert(~isempty(answers{1,1}));
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));

% A figure number given by name opens that figure, as by position
close all;
fcn_BoundedAStar_planPathThroughPolytopes(inputs{:},FigNum=fig_num);
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% The same option in both forms at once is refused
flagWasRefused = false;
try
    fcn_BoundedAStar_planPathThroughPolytopes(inputs{:},firstOption,fig_num,FigNum=fig_num);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:planPathThroughPolytopes:optionGivenTwice');
end
assert(flagWasRefused);

%% TEST case: the order in which a box lists its corners changes nothing
fig_num = 20094;
fprintf(1,'Figure %.0f: TEST case: the order in which a box lists its corners changes nothing\n',fig_num);

% MapGen turns a clockwise list around when it fills in the fields. Here the
% corners are given both ways, also without MapGen's turning
corners = [40 45; 60 45; 60 70; 40 70; 40 45];
counterClockwise = fcn_MapGen_polytopesFillFieldsFromVertices(struct('vertices',corners));
turned = fcn_MapGen_polytopesFillFieldsFromVertices(struct('vertices',flipud(corners)));
clockwise = counterClockwise;
clockwise.vertices = flipud(corners);
clockwise.xv = clockwise.vertices(1:4,1)';
clockwise.yv = clockwise.vertices(1:4,2)';
clockwise.distances = vecnorm(diff(clockwise.vertices),2,2);
for box = {counterClockwise, turned, clockwise}
    [route, cost] = fcn_BoundedAStar_planPathThroughPolytopes(box{1},[0 50],[100 50],'legacy',[],-1);
    assert(abs(cost-(20+2*sqrt(40^2+5^2)))<1e-9); % along the lower side
    assert(isequal(route(:,1:2),[0 50; 40 45; 60 45; 100 50]));

    % A start on a side counts as inside the box, so there is no route
    [route, cost, err] = fcn_BoundedAStar_planPathThroughPolytopes(box{1},[40 50],[100 50],'legacy',[],-1);
    assert(isempty(route) && isempty(cost) && 1==err);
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

% %% Basic example - NO FIGURE
% figNum = 80001;
% fprintf(1,'Figure: %.0f: FAST mode, empty figNum\n',figNum);
% figure(figNum); close(figNum);
% 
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

%% BUG 

%% BUG case: a plot when the start is inside an obstacle (B025)
figNum = 90025;
fprintf(1,'Figure: %.0f: BUG case, a plot when the start is inside an obstacle\n',figNum);

% The function gives no route then, but the plot of it stopped with an error
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
[route, cost, err] = fcn_BoundedAStar_planPathThroughPolytopes(box, [50 50], [100 50], 'legacy', FigNum=figNum);
assert(isempty(route));
assert(isempty(cost));
assert(any(err));
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% TEST case: wrong inputs are refused
figNum = 20003;
fprintf(1,'Figure: %.0f: TEST case, wrong inputs are refused\n',figNum);

clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
badCalls = {
    {3, [0 50], [100 50], 'legacy'},          'BoundedAStar:planPathThroughPolytopes:polytopes'
    {box, [0 50 1], [100 50], 'legacy'},      'BoundedAStar:planPathThroughPolytopes:startXY'
    {box, [0 50], [100 nan], 'legacy'},       'BoundedAStar:planPathThroughPolytopes:finishXY'};
for ith_bad = 1:size(badCalls,1)
    foundName = 'no error';
    try
        fcn_BoundedAStar_planPathThroughPolytopes(badCalls{ith_bad,1}{:});
    catch ME
        foundName = ME.identifier;
    end
    assert(strcmp(foundName,badCalls{ith_bad,2}));
end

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
