%% script_demo_BoundedAStar_movingWall
% Demo: get past a wall that moves. The trick is to make time a third axis:
% the moving wall then stands still, and planning is again a search for a way
% between points that can see each other. It uses these functions, of this repo, Timespace and VGraph:
%       fcn_Timespace_interpolatePolytopesInTime
%       fcn_VGraph_3dGraphGlobal
%       fcn_BoundedAStar_generateCostGraph
%       fcn_BoundedAStar_planPathOnGraph3D
%
% How to run: first run script_demo_BoundedAStar from the repo root (it puts
% this repo's folders and libraries on the path), then either choose this
% demo from its menu, or type:
%       script_demo_BoundedAStar_movingWall
% To open it at a chosen panel (as an explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 3; script_demo_BoundedAStar_movingWall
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
% - First write of the script, after an idea of S. Harnett's (script_test_3d).
%   % It takes the place of script_demo_fcn_BoundedAStar_Astar3d
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the VGraph library, where this function lives now:
%   % * fcn_VGraph_3dGraphGlobal (it does not need the time step dt)
% - Uses the Timespace library, too: fcn_Timespace_interpolatePolytopesInTime

% TO-DO:
%
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


%% Settings for this demo
secondsPerStep = 2;    % how long each step shows while playing
secondsPerMove = 0.4;  % the same, for the panels that show movement
speedLimit = 0.25;     % how far the vehicle can go in one unit of time
lastTime = 20;         % the wall moves from time 0 until this time

%% Check that this repo is set up
% Demo scripts use the repo's functions, so the path must be set first.
if ~exist('fcn_BoundedAStar_planPathOnGraph3D','file') || ~exist('fcn_BoundedAStar_demoPanels','file')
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
goalText = sprintf('%s: plan past a moving wall, with time as the third axis', demoLabel);
if exist('demoStartPanel','var')
	startPanel = demoStartPanel;
	clear demoStartPanel
else
	startPanel = 1;
end

%% The work: every result the panels show, computed first
% The wall: a line from x = 1 to x = 2 at time 0, which moves 1 to the right.
% One row per corner and time: [x y time corner]
clear wall
wall.vertices = [1 1 0 1; 2 1 0 2; 3 1 lastTime 2; 2 1 lastTime 1];

% In x, y and time the wall is a flat sheet, made of two triangles
sheet = wall.vertices(:,1:3);
wallTriangles = [sheet(1,:) sheet(2,:) sheet(3,:); sheet(1,:) sheet(3,:) sheet(4,:)];

% The points a route may use: both ends of the wall at every whole time, the
% start at time 0, and the finish at every whole time. Reaching any one of
% these finishes counts
[wallPoints, wall] = fcn_Timespace_interpolatePolytopesInTime(wall, 1, -1);
wallPoints = wallPoints(:,1:3);
start  = [1.5 0 0];
finish = [repmat([1.5 2],lastTime,1) (1:lastTime)'];

% Which points can be reached from which: forward in time, not faster than
% the speed limit, and not through the wall
visibilityGraph = fcn_VGraph_3dGraphGlobal(wallPoints, start, finish, wallTriangles, speedLimit, wall, FigNum=-1);

% The earliest arrival: here a leg costs the time it takes
numWallPoints = size(wallPoints,1);
allPoints = [wallPoints; start; finish];
allPoints = [allPoints (1:size(allPoints,1))']; % each point gets a number
wallRows   = allPoints(1:numWallPoints,:);
startRow   = allPoints(numWallPoints+1,:);
finishRows = allPoints(numWallPoints+2:end,:);
[costGraph, heuristicCosts] = fcn_BoundedAStar_generateCostGraph(wallRows, startRow, finishRows, 'time or z only', FigNum=-1);
[arrivalTime, route] = fcn_BoundedAStar_planPathOnGraph3D(visibilityGraph, costGraph, heuristicCosts, wallRows, startRow, finishRows, FigNum=-1);

% For comparison: driving straight ahead, without waiting
timeAtWall = norm(sheet(1,2)-start(2))/speedLimit;

% What the drawing functions need, in one structure
sceneData.Start = start;
sceneData.Finish = finish;
sceneData.LastTime = lastTime;
sceneData.WallEnds = @(atTime) [1 2] + atTime/lastTime; % x of the wall's two ends
sceneData.Sheet = sheet;
sceneData.AllPoints = allPoints;
sceneData.WallPoints = wallPoints;
sceneData.ReachableFromStart = find(visibilityGraph(startRow(4),:) & (1:size(allPoints,1))~=startRow(4));
sceneData.Route = route;

%% The panels: one per step of the story
% Each panel draws its whole scene from scratch, so any panel can be shown
% again. Panels 2 and 6 have one step per unit of time.
drawMap   = @(demoAxes, stepIndex) fcn_INTERNAL_drawMap(demoAxes, sceneData, 0, false);
drawMove  = @(demoAxes, stepIndex) fcn_INTERNAL_drawMap(demoAxes, sceneData, 2*(stepIndex-1), false);
drawTrip  = @(demoAxes, stepIndex) fcn_INTERNAL_drawMap(demoAxes, sceneData, stepIndex-1, true);
drawSpace = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawTimeSpace(demoAxes, sceneData, stage);
panels = [ ...
	fcn_INTERNAL_makePanel({'Panel 1 (goal): reach the finish as early as possible. A wall is in the way, and it moves'}, ...
	1, secondsPerStep, drawMap); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 2 (setup): the wall moves to the right, from time 0 to time %.0f', lastTime); ...
	sprintf('Driving straight ahead at full speed (%.2f) meets the wall at time %.0f', speedLimit, timeAtWall)}, ...
	lastTime/2+1, secondsPerMove, drawMove); ...
	fcn_INTERNAL_makePanel({'Panel 3: the same with time as the third axis, upward. The moving wall is a sheet that stands still'; ...
	'The finish is there at every time, so it is a column of points'}, ...
	1, 2*secondsPerStep, drawSpace(1)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 4: %.0f points: the ends of the wall at each time, the start and the finishes', size(allPoints,1)); ...
	'The green lines show where the start can go: upward in time, not too fast, and not through the sheet'}, ...
	1, 2*secondsPerStep, drawSpace(2)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 5: the route with the earliest arrival, at time %.0f, past an end of the wall', arrivalTime)}, ...
	1, 2*secondsPerStep, drawSpace(3)); ...
	fcn_INTERNAL_makePanel({'Panel 6: the trip on the map. The vehicle gets to the end of the wall just as the wall leaves'}, ...
	arrivalTime+1, secondsPerMove, drawTrip); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 7 (summary): arrival at time %.0f, through %.0f points in x, y and time', arrivalTime, size(route,1)); ...
	'Notice: the planner knows nothing about movement. It finds a way between points, and time is one of their numbers.'; ...
	['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.']}, ...
	1, secondsPerStep, drawSpace(3))];

%% Play the panels
fcn_BoundedAStar_demoPanels(panels, Goal=goalText, FigureTag='script_demo_BoundedAStar_movingWall', StartPanel=startPanel);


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

%% fcn_INTERNAL_drawMap
function stepLines = fcn_INTERNAL_drawMap(demoAxes, sceneData, atTime, flagShowTrip)
% The map from above at one time: the wall, and if asked for, the vehicle and
% the way it has come
stepLines = {};
grid(demoAxes,'on');
axis(demoAxes,'equal');
xlim(demoAxes,[0.4 3.4]);
ylim(demoAxes,[-0.3 2.3]);
xlabel(demoAxes,'x');
ylabel(demoAxes,'y');
title(demoAxes,sprintf('Time %.0f', atTime));
plot(demoAxes, sceneData.WallEnds(atTime), [1 1], '-', 'Color', [0.2 0.2 0.8], 'LineWidth', 8, 'DisplayName', 'Wall');
plot(demoAxes, sceneData.Start(1), sceneData.Start(2), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0 0.6 0], 'MarkerEdgeColor', 'k', 'DisplayName', 'Start');
plot(demoAxes, sceneData.Finish(1,1), sceneData.Finish(1,2), 's', 'MarkerSize', 11, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'DisplayName', 'Finish');
if flagShowTrip
	route = sceneData.Route;
	atTime = min(atTime, route(end,3));
	vehicleXY = interp1(route(:,3), route(:,1:2), atTime);
	wayXY = [route(route(:,3)<atTime,1:2); vehicleXY];
	plot(demoAxes, wayXY(:,1), wayXY(:,2), '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 3, 'DisplayName', 'Way so far');
	plot(demoAxes, vehicleXY(1), vehicleXY(2), 'd', 'MarkerSize', 12, 'MarkerFaceColor', [0.85 0.33 0.1], 'MarkerEdgeColor', 'k', 'DisplayName', 'Vehicle');
end
legend(demoAxes); % fcn_BoundedAStar_demoPanels places it under the plot
end % Ends fcn_INTERNAL_drawMap

%% fcn_INTERNAL_drawTimeSpace
function stepLines = fcn_INTERNAL_drawTimeSpace(demoAxes, sceneData, stage)
% The map with time upward. 1 the wall's sheet, the start and the finishes,
% 2 also the wall's points and the legs from the start, 3 the route instead
stepLines = {};
grid(demoAxes,'on');
view(demoAxes,[-60 20]);
xlim(demoAxes,[0.5 3.5]);
ylim(demoAxes,[0 2]);
zlim(demoAxes,[0 sceneData.LastTime]);
xlabel(demoAxes,'x');
ylabel(demoAxes,'y');
zlabel(demoAxes,'time');
patch(demoAxes, 'XData', sceneData.Sheet(:,1), 'YData', sceneData.Sheet(:,2), 'ZData', sceneData.Sheet(:,3), ...
	'FaceColor', [0.2 0.2 0.8], 'FaceAlpha', 0.3, 'EdgeColor', [0.2 0.2 0.8], 'LineWidth', 2, 'DisplayName', 'Wall over time');
if stage == 2
	numLegs = numel(sceneData.ReachableFromStart);
	legLines = nan(3*numLegs,3); % a row of NaN after each leg keeps them apart
	legLines(1:3:end,:) = repmat(sceneData.Start,numLegs,1);
	legLines(2:3:end,:) = sceneData.AllPoints(sceneData.ReachableFromStart,1:3);
	plot3(demoAxes, legLines(:,1), legLines(:,2), legLines(:,3), '-', 'Color', [0.4 0.75 0.4], 'DisplayName', 'Can be reached from the start');
	plot3(demoAxes, sceneData.WallPoints(:,1), sceneData.WallPoints(:,2), sceneData.WallPoints(:,3), '.', ...
		'Color', [0.2 0.2 0.8], 'MarkerSize', 12, 'DisplayName', 'Ends of the wall');
end
if stage == 3
	plot3(demoAxes, sceneData.Route(:,1), sceneData.Route(:,2), sceneData.Route(:,3), '.-', ...
		'Color', [0.85 0.33 0.1], 'LineWidth', 3, 'MarkerSize', 22, 'DisplayName', 'Route');
end
plot3(demoAxes, sceneData.Finish(:,1), sceneData.Finish(:,2), sceneData.Finish(:,3), 'rs', 'MarkerSize', 6, 'MarkerFaceColor', 'r', 'DisplayName', 'Finish, at each time');
plot3(demoAxes, sceneData.Start(1), sceneData.Start(2), sceneData.Start(3), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0 0.6 0], 'MarkerEdgeColor', 'k', 'DisplayName', 'Start');
legend(demoAxes); % fcn_BoundedAStar_demoPanels places it under the plot
end % Ends fcn_INTERNAL_drawTimeSpace
