% script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath
% a basic test of a function to calculate minimum perimeter path

% Revision history
% 2025_07_25 - K. Hayes, kxh1031@psu.edu
% -- first write of script, code taken from example originally in
%    fcn_bounding_ellipse_min_perimeter_path
% 2025_10_03 - K. Hayes
% -- changed name to
%    script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPa to avoid
%    overlength error
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Changed the name back to the full one, so that script_test_all_functions
%   % finds this test. The name has 65 characters: MATLAB versions with the old
%   % limit of 63 cannot run it, R2025b can
% - Added TEST cases 20001 to 20005 with known answers, FAST mode cases, and
%   % BUG case 90017. Before, this script only plotted
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls functions by their new names (IVSG template)
% - Added a TEST case: options by name and by position give the same answer
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the PlannerTools library, where these functions live now:
%   % * fcn_PlannerTools_linePolytopeIntersections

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

% Generate polytopes
polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 100],([]),([100 100]),(-1));

% Trim polytopes from edges
trim_polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0 0 100 100], (-1));

% Shrink polytopes to form obstacle field
shrunk_polytopes = fcn_MapGen_polytopesShrinkEvenly(trim_polytopes, 2.5, (-1));
point_tot = length([shrunk_polytopes.xv]);

% Specify start, finish points
start = [0 50 point_tot+1 0 0];
finish = [100 50 point_tot+2 -1 0];

% Create visibility graph
[clear_pts,blocked_pts,D,di,dj,num_int,xiP,yiP,xiQ,yiQ,xjP,yjP,xjQ,yjQ] = fcn_VGraph_clearAndBlockedPoints(shrunk_polytopes,start,finish);

% Determine polytopes that have intersections with the visibility graph (?)
intersections=fcn_PlannerTools_linePolytopeIntersections(xiP,yiP,xiQ,yiQ,xjP,yjP,D,di,num_int,shrunk_polytopes);
intersectedPolytopes = shrunk_polytopes(intersections(end).obstacles);

% Call function to calcluate the minimum perimeter path (?)
max_dist=fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(intersectedPolytopes,intersections,start,finish,(fig_num));

% Plot results
plotFormat.LineWidth = 2;
plotFormat.MarkerSize = 10;
plotFormat.LineStyle = '-';
plotFormat.Color = [0 0 1];

% fillFormat = [1 0 0 0 0.5];
fillFormat = [];
fcn_MapGen_plotPolytopes(shrunk_polytopes, (plotFormat),(fillFormat),(fig_num));

plotFormat.LineWidth = 2;
plotFormat.MarkerSize = 10;
plotFormat.LineStyle = '-';
plotFormat.Color = [1 0 0];

% fillFormat = [1 0 0 0 0.5];
fillFormat = [];
fcn_MapGen_plotPolytopes(intersectedPolytopes, (plotFormat),(fillFormat),(fig_num));



plot([start(1) finish(1)],[start(2) finish(2)],'k--','linewidth',2)
for xing = 1:length(intersections(end).index)
    plot(intersections(end).points(xing,1),intersections(end).points(xing,2),'kx','linewidth',1)
end
sgtitle(titleString)

% Check variable types and sizes
assert(isnumeric(max_dist));
assert(isscalar(max_dist));

% Check variable values
% The walk goes around obstacles, so it is longer than the straight line (100)
assert(max_dist>100);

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

%% TEST case: one box on the line, with a known length
fig_num = 20001;
fprintf(1,'Figure %.0f: TEST case: one box on the line, with a known length\n',fig_num);

% The line y = 50 enters the box at (40,50) and leaves it at (60,50)
clear box intersections
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
start  = [0 50 5 0 0];
finish = [100 50 6 -1 0];
intersections.points = [40 50; 60 50];
intersections.index = [1 1];
intersections.obstacles = [1 1];

max_dist = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(box([1 1]),intersections,start,finish);

% 40 to the box, then under it (5 down, 20 along, 5 up; the way over it is
% 20+20+20 = 60), then 40 to the finish
assert(abs(max_dist-(40+30+40))<1e-9);

%% TEST case: two boxes, walked in both directions
fig_num = 20002;
fprintf(1,'Figure %.0f: TEST case: two boxes, walked in both directions\n',fig_num);

% The first box is shorter underneath (30), the second one is shorter over the
% top: 10 up, 10 along, 10 down (30, against 20+10+20 = 50 underneath)
clear boxes
boxes(1).vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
boxes(2).vertices = [70 30; 80 30; 80 60; 70 60; 70 30];
boxes = fcn_MapGen_polytopesFillFieldsFromVertices(boxes);
expected = 40+30+10+30+20;

assert(abs(fcn_INTERNAL_walk(boxes,[0 50],[100 50])-expected)<1e-9);
assert(abs(fcn_INTERNAL_walk(boxes,[100 50],[0 50])-expected)<1e-9);
assert(abs(fcn_INTERNAL_walk(boxes([2 1]),[0 50],[100 50])-expected)<1e-9); % the order of the boxes does not matter

%% TEST case: the start is on the edge of a box
fig_num = 20003;
fprintf(1,'Figure %.0f: TEST case: the start is on the edge of a box\n',fig_num);

% The planner asks this from every corner that it reaches. The walk starts with
% the way under the first box (30)
clear boxes
boxes(1).vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
boxes(2).vertices = [70 30; 80 30; 80 60; 70 60; 70 30];
boxes = fcn_MapGen_polytopesFillFieldsFromVertices(boxes);

assert(abs(fcn_INTERNAL_walk(boxes(1),[40 50],[100 50])-(30+40))<1e-9);
assert(abs(fcn_INTERNAL_walk(boxes,[40 50],[100 50])-(30+10+30+20))<1e-9);

%% TEST case: the start is inside a box
fig_num = 20004;
fprintf(1,'Figure %.0f: TEST case: the start is inside a box\n',fig_num);

% There is no walk around a box from its inside. The function then gives a
% large value: at least twice the straight line (here 50)
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
assert(fcn_INTERNAL_walk(box,[50 50],[100 50])>=100);

%% TEST case: many lines through a field, against a separate calculation
fig_num = 20005;
fprintf(1,'Figure %.0f: TEST case: many lines through a field, against a separate calculation\n',fig_num);

polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 100],([]),([100 100]),(-1));
polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0 0 100 100], (-1));
polytopes = fcn_MapGen_polytopesShrinkEvenly(polytopes, 2.5, (-1));

startHeights  = 100*mod((1:40)*0.618,1); % spread over the map, the same every time
finishHeights = 100*mod((1:40)*0.414,1);
for ith_line = 1:40
    startXY  = [0 startHeights(ith_line)];
    finishXY = [100 finishHeights(ith_line)];
    max_dist = fcn_INTERNAL_walk(polytopes,startXY,finishXY);
    assert(abs(max_dist-fcn_INTERNAL_separateWalk(polytopes,startXY,finishXY))<1e-6);
end

%% TEST case: options by name and by position give the same answer
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: options by name and by position give the same answer\n',fig_num);

clear intersections
clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
intersections.points = [40 50; 60 50];
intersections.index = [1 1];
intersections.obstacles = [1 1];
inputs = {box([1 1]),intersections,[0 50 5 0 0],[100 50 6 -1 0]};

answers = cell(3,1);
[answers{1,:}] = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(inputs{:},-1);
[answers{2,:}] = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(inputs{:},FigNum=-1);
[answers{3,:}] = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(inputs{:},FigNum=[]);
assert(~isempty(answers{1,1}));
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));

% A figure number given by name works as by position. (This function takes one,
% but draws nothing, so no figure is expected)
assert(isequaln(answers{1,1},fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(inputs{:},FigNum=fig_num)));
assert(isequaln(answers{1,1},fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(inputs{:},fig_num)));

% The same option in both forms at once is refused
flagWasRefused = false;
try
    fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(inputs{:},fig_num,FigNum=fig_num);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:calculateBoundingEllipseMinPerimPath:optionGivenTwice');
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

%% Basic example - NO FIGURE, empty fig_num and FAST MODE
fig_num = 80001;
fprintf(1,'Figure: %.0f: FAST mode, empty fig_num and fig_num=-1\n',fig_num);

% The box of case 20001
clear box intersections
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
start  = [0 50 5 0 0];
finish = [100 50 6 -1 0];
intersections.points = [40 50; 60 50];
intersections.index = [1 1];
intersections.obstacles = [1 1];

max_dist = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(box([1 1]),intersections,start,finish,([]));
assert(abs(max_dist-110)<1e-9);
max_dist = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(box([1 1]),intersections,start,finish,(-1));
assert(abs(max_dist-110)<1e-9);

% Make sure no plot opened up
assert(isempty(findall(groot,'Type','figure')));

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

%% BUG case: the result is never shorter than the best route (B017)
fig_num = 90017;
fprintf(1,'Figure: %.0f: BUG case, never shorter than the best route\n',fig_num);

% The planner searches only for routes up to this length, so a value that is too
% small hides the best route. Both maps have a line that meets an obstacle
% exactly in a corner

% A box, then an obstacle whose lowest corner is on the line. The best route goes
% under the box. The function gave 80, less than the straight line (100)
clear obstacles
obstacles(1).vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
obstacles(2).vertices = [80 50; 90 60; 80 70; 70 60; 80 50];
obstacles = fcn_MapGen_polytopesFillFieldsFromVertices(obstacles);
bestRoute = 2*sqrt(40^2+5^2)+20;
assert(fcn_INTERNAL_walk(obstacles,[0 50],[100 50])>=bestRoute);

% A long wall, whose two side corners are on the line. The best route goes past
% one of its ends, 150 away. The function gave 200, and the planner found no route
clear wall
wall.vertices = [50 -100; 51 50; 50 200; 49 50; 50 -100];
wall = fcn_MapGen_polytopesFillFieldsFromVertices(wall);
bestRoute = 2*sqrt(50^2+150^2);
assert(fcn_INTERNAL_walk(wall,[0 50],[100 50])>=bestRoute);

[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(wall, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish
[cost,route] = fcn_BoundedAStar_planPath(start,finish,wall,all_pts,all_pts,'legacy',([]),(-1));
assert(isequal(3,size(route,1)));
assert(abs(cost-bestRoute)<1e-6);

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

%% fcn_INTERNAL_walk
function max_dist = fcn_INTERNAL_walk(polytopes,startXY,finishXY)
% Finds where the line crosses the obstacles, as the planner does, and gives the
% result of the function under test
Npoints = length([polytopes.xv]);
start  = [startXY  Npoints+1  0 0];
finish = [finishXY Npoints+2 -1 0];
[~,~,D,di,~,num_int,xiP,yiP,xiQ,yiQ,xjP,yjP] = fcn_VGraph_clearAndBlockedPoints(polytopes,start,finish);
intersections = fcn_PlannerTools_linePolytopeIntersections(xiP,yiP,xiQ,yiQ,xjP,yjP,D,di,num_int,polytopes);
intersections = intersections(end);
max_dist = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(polytopes(intersections.obstacles),intersections,start,finish);
end % Ends fcn_INTERNAL_walk

%% fcn_INTERNAL_separateWalk
function total = fcn_INTERNAL_separateWalk(polytopes,startXY,finishXY)
% The same length, calculated in another way with MATLAB's polyshape. The line
% cuts an obstacle into two parts; each way around is the outline of one part
% without the cut. The shorter way replaces the piece of the line inside
total = norm(finishXY-startXY);
along = (finishXY-startXY)/total;
side  = [-along(2) along(1)];
leftOfLine = polyshape(startXY + 1000*[-along; along; along+side; -along+side]);
for ith_poly = 1:length(polytopes)
    shape = polyshape(polytopes(ith_poly).vertices(1:end-1,:));
    pieceInside = intersect(shape,[startXY; finishXY]);
    if ~isempty(pieceInside)
        cut = norm(pieceInside(end,:)-pieceInside(1,:));
        oneWay   = perimeter(intersect(shape,leftOfLine)) - cut;
        otherWay = perimeter(shape) - oneWay;
        total = total - cut + min(oneWay,otherWay);
    end
end
end % Ends fcn_INTERNAL_separateWalk

