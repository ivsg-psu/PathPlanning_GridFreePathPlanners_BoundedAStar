%% script_demo_BoundedAStar_boundedSearch
% Demo: plan the shortest route through a field of obstacles, and see how the
% bounded A* planner looks only at the obstacles near the straight line. It
% uses these functions of this repo:
%       fcn_BoundedAStar_planPathThroughPolytopes
%       fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath
%       fcn_BoundedAStar_calculateBoundingEllipsePolytope
%       fcn_BoundedAStar_planPathOnGraph
%
% How to run: first run script_demo_BoundedAStar from the repo root (it puts
% this repo's folders and libraries on the path), then either choose this
% demo from its menu, or type:
%       script_demo_BoundedAStar_boundedSearch
% To open it at a chosen panel (as an explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 4; script_demo_BoundedAStar_boundedSearch
%
% It shows its work as panels in one figure, played by
% fcn_BoundedAStar_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% This script was written on 2026_12_26 by S. Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: demo script v2.1 (2026-12-22)

% REVISION HISTORY:
%
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of the script. It takes the place of
%   % script_demo_fcn_BoundedAStar_Astar
% - All lines are solid, none dotted or dashed

% TO-DO:
%
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


%% Settings for this demo
secondsPerStep = 2; % how long each step shows while playing

%% Check that this repo is set up
% Demo scripts use the repo's functions, so the path must be set first.
if ~exist('fcn_BoundedAStar_planPathThroughPolytopes','file') || ~exist('fcn_BoundedAStar_demoPanels','file')
	error('Run script_demo_BoundedAStar first, from the repo root: it puts this repo''s folders on the path.');
end

%% The goal, and the panel to start at
% The menu sets demoMenuChoice just before it runs this script, so the
% figure carries the option's number. A reader (or an explanation file)
% may set demoStartPanel to open the demo at that panel.
if exist('demoMenuChoice','var')
	demoLabel = sprintf('Demo %s', demoMenuChoice);
	clear demoMenuChoice
else
	demoLabel = 'Demo';
end
goalText = sprintf('%s: plan around obstacles, searching only near the line', demoLabel);
if exist('demoStartPanel','var')
	startPanel = demoStartPanel;
	clear demoStartPanel
else
	startPanel = 1;
end

%% The work: every result the panels show, computed first
% The obstacles: tiles that fill a map of 100 by 100, each made a bit smaller
tiles = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 100], [], [100 100], -1);
tiles = fcn_MapGen_polytopesDeleteByAABB(tiles, [0 0 100 100], -1);
polytopes = fcn_MapGen_polytopesShrinkEvenly(tiles, 2.5, -1);
startXY  = [0 50];
finishXY = [100 50];

% The route, in one call. 'legacy' means: always go around obstacles
[route, routeLength] = fcn_BoundedAStar_planPathThroughPolytopes(polytopes, startXY, finishXY, 'legacy', FigNum=-1);

% How the planner limits its search. These are its first steps, taken here
% one by one, to show them. First, which obstacles does the line cross?
[allPoints, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, startXY, finishXY, -1);
corners = allPoints(allPoints(:,4)>0,:); % leaves out the start and finish
nearPolytopes = fcn_PlannerTools_polytopesNearLine(start, finish, polytopes, FigNum=-1);
[~,~,D,di,~,numCrossings,xiP,yiP,xiQ,yiQ,xjP,yjP] = fcn_VGraph_clearAndBlockedPoints(nearPolytopes, start, finish);
crossings = fcn_PlannerTools_linePolytopeIntersections(xiP,yiP,xiQ,yiQ,xjP,yjP,D,di,numCrossings,nearPolytopes);
crossedPolytopes = nearPolytopes(crossings.obstacles);

% Second, a route that surely exists: along the line, and around each crossed
% obstacle on its shorter side. The best route cannot be longer than this
knownLength = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(crossedPolytopes, crossings, start, finish, FigNum=-1);

% Third, the corners that such a route can reach are inside an ellipse with
% the start and finish as its two focus points. The planner uses the box
% around that ellipse, which is quicker to check
straightLength = norm(finishXY-startXY);
halfWidth = sqrt((knownLength/2)^2 - (straightLength/2)^2);
extraLength = (knownLength-straightLength)/2;
[~, searchBox, cornersInBox] = fcn_BoundedAStar_calculateBoundingEllipsePolytope(...
	start, finish, polytopes, corners, corners, halfWidth*[1 1], extraLength*[1 1], FigNum=-1);

% To check the route: search ALL corners, without a limit
visibilityGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, allPoints, allPoints, [], -1);
[costGraph, heuristicCosts] = fcn_BoundedAStar_generateCostGraph(corners, start, finish, 'xy spatial only', FigNum=-1);
fullSearchLength = fcn_BoundedAStar_planPathOnGraph(visibilityGraph, costGraph, heuristicCosts, corners, start, finish, [], FigNum=-1);

% What the drawing function needs, in one structure
angles = linspace(0,2*pi,200)';
sceneData.Start = startXY;
sceneData.Finish = finishXY;
sceneData.Polytopes = polytopes;
sceneData.CrossedPolytopes = crossedPolytopes(fcn_INTERNAL_firstOfEach(crossings.obstacles));
sceneData.SearchBox = searchBox([1:end 1],:);
sceneData.Ellipse = [mean([startXY(1) finishXY(1)])+knownLength/2*cos(angles), startXY(2)+halfWidth*sin(angles)];
sceneData.Corners = corners;
sceneData.CornersInBox = cornersInBox;
sceneData.Route = route;

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again.
if abs(fullSearchLength-routeLength)<1e-6
	checkText = 'finds the same length';
else
	checkText = sprintf('finds %.2f', fullSearchLength);
end
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage);
panels = [ ...
	fcn_INTERNAL_makePanel({'Panel 1 (goal): the shortest route from the start to the finish, around all obstacles'}, ...
	1, secondsPerStep, drawStage(1)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 2 (setup): %.0f obstacles with %.0f corners. The shortest route turns only at corners', length(polytopes), size(corners,1))}, ...
	1, secondsPerStep, drawStage(2)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 3: the straight line, %.0f long, crosses %.0f obstacles', straightLength, length(sceneData.CrossedPolytopes)); ...
	sprintf('Along the line and around each of these is a route of %.1f. The best one cannot be longer', knownLength)}, ...
	1, 2*secondsPerStep, drawStage(3)); ...
	fcn_INTERNAL_makePanel({'Panel 4: so every corner outside this ellipse is too far away. The planner uses the box around it'; ...
	sprintf('Only %.0f of the %.0f corners are left to search', size(cornersInBox,1), size(corners,1))}, ...
	1, 2*secondsPerStep, drawStage(4)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 5: the route that bounded A* finds, %.2f long, with %.0f turns', routeLength, size(route,1)-2)}, ...
	1, secondsPerStep, drawStage(5)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 6 (summary): the route is %.1f percent longer than the straight line. A search of all corners %s', ...
	100*(routeLength/straightLength-1), checkText); ...
	'Notice: at each corner, the planner draws a new and smaller box for the rest of the way.'; ...
	['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.']}, ...
	1, secondsPerStep, drawStage(6))];

%% Play the panels
fcn_BoundedAStar_demoPanels(panels, Goal=goalText, FigureTag='script_demo_BoundedAStar_boundedSearch', StartPanel=startPanel);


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
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% fcn_INTERNAL_makePanel
function panel = fcn_INTERNAL_makePanel(lines, numSteps, secondsPerStep, drawFunction)
% One panel, with the fields fcn_BoundedAStar_demoPanels reads
panel.Lines = lines;
panel.Nsteps = numSteps;
panel.Seconds = secondsPerStep;
panel.DrawFcn = drawFunction;
end % Ends fcn_INTERNAL_makePanel

%% fcn_INTERNAL_firstOfEach
function firstPlaces = fcn_INTERNAL_firstOfEach(numbers)
% Where each different number is first found in a list
[~, firstPlaces] = unique(numbers);
end % Ends fcn_INTERNAL_firstOfEach

%% fcn_INTERNAL_drawScene
function stepLines = fcn_INTERNAL_drawScene(demoAxes, sceneData, stage)
% Draws the scene up to a stage into cleared axes. 1 the start and finish,
% 2 the obstacles, 3 the straight line and what it crosses, 4 the ellipse,
% the box and the corners in it, 5 the route, 6 the summary (the route alone)
stepLines = {};
grid(demoAxes,'on');
axis(demoAxes,'equal');
xlim(demoAxes,[-12 112]);
ylim(demoAxes,[-3 103]);
xlabel(demoAxes,'x');
ylabel(demoAxes,'y');

% Stage 2: the obstacles
if stage >= 2
	fcn_INTERNAL_drawPolytopes(demoAxes, sceneData.Polytopes, [0.5 0.5 0.5], 'Obstacles');
end

% Stage 3: the straight line, and the obstacles it crosses
if stage == 3 || stage == 4
	fcn_INTERNAL_drawPolytopes(demoAxes, sceneData.CrossedPolytopes, [1 0.6 0], 'Crossed by the line');
	plot(demoAxes, [sceneData.Start(1) sceneData.Finish(1)], [sceneData.Start(2) sceneData.Finish(2)], 'k-', 'LineWidth', 1.5, 'DisplayName', 'Straight line');
end

% Stage 4: the ellipse, the box around it, and the corners in the box
if stage == 4 || stage == 5
	plot(demoAxes, sceneData.SearchBox(:,1), sceneData.SearchBox(:,2), '-', 'Color', [0.5 0 0.6], 'LineWidth', 2, 'DisplayName', 'Search box');
	plot(demoAxes, sceneData.CornersInBox(:,1), sceneData.CornersInBox(:,2), '.', 'Color', [0.5 0 0.6], 'MarkerSize', 12, 'DisplayName', 'Corners to search');
end
if stage == 4
	plot(demoAxes, sceneData.Ellipse(:,1), sceneData.Ellipse(:,2), '-', 'Color', [0.8 0.4 0.9], 'LineWidth', 2, 'DisplayName', 'Ellipse');
end

% Stage 5: the route
if stage >= 5
	plot(demoAxes, sceneData.Route(:,1), sceneData.Route(:,2), 'b.-', 'LineWidth', 3, 'MarkerSize', 20, 'DisplayName', 'Route');
end

% Stage 1: the start and the finish, on top of the rest
plot(demoAxes, sceneData.Start(1), sceneData.Start(2), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0 0.6 0], 'MarkerEdgeColor', 'k', 'DisplayName', 'Start');
plot(demoAxes, sceneData.Finish(1), sceneData.Finish(2), 's', 'MarkerSize', 11, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'DisplayName', 'Finish');
legend(demoAxes); % fcn_BoundedAStar_demoPanels places it under the plot
end % Ends fcn_INTERNAL_drawScene

%% fcn_INTERNAL_drawPolytopes
function fcn_INTERNAL_drawPolytopes(demoAxes, polytopes, plotColor, labelText)
% Draws each polytope as an outline with a light fill, with one legend entry
for ith_poly = 1:length(polytopes)
	patchHandle = patch(demoAxes, 'XData', polytopes(ith_poly).vertices(:,1), 'YData', polytopes(ith_poly).vertices(:,2), ...
		'FaceColor', plotColor, 'FaceAlpha', 0.4, 'EdgeColor', plotColor, 'LineWidth', 1.5, 'DisplayName', labelText);
	if ith_poly > 1
		set(patchHandle,'HandleVisibility','off');
	end
end
end % Ends fcn_INTERNAL_drawPolytopes
