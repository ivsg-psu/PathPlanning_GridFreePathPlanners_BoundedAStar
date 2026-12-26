%% script_demo_BoundedAStar_plannerModes
% Demo: an obstacle that can be crossed, at a cost, and what each of the four
% planner modes makes of it. It uses this function of this repo:
%       fcn_BoundedAStar_planPathThroughPolytopes
%
% How to run: first run script_demo_BoundedAStar from the repo root (it puts
% this repo's folders and libraries on the path), then either choose this
% demo from its menu, or type:
%       script_demo_BoundedAStar_plannerModes
% To open it at a chosen panel (as an explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 4; script_demo_BoundedAStar_plannerModes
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
% - First write of the script

% TO-DO:
%
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


%% Settings for this demo
secondsPerStep = 2;  % how long each step shows while playing
lowCost  = 0.3;      % crossing is 30 percent harder than free space
highCost = 2;        % crossing is 3 times as hard as free space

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
goalText = sprintf('%s: around, or through? The four planner modes', demoLabel);
if exist('demoStartPanel','var')
	startPanel = demoStartPanel;
	clear demoStartPanel
else
	startPanel = 1;
end

%% The work: every result the panels show, computed first
% One obstacle with six corners, such as a patch of mud
clear mud
mud.vertices = [40 30; 50 10; 60 30; 60 70; 50 90; 40 70; 40 30];
mud = fcn_MapGen_polytopesFillFieldsFromVertices(mud);
mud = fcn_MapGen_polytopesSetCosts(mud, lowCost, -1);
startXY  = [0 50];
finishXY = [100 50];

% The same map, planned in each mode
[routeAround,  costAround]  = fcn_BoundedAStar_planPathThroughPolytopes(mud, startXY, finishXY, 'legacy', FigNum=-1);
[routeThrough, costThrough] = fcn_BoundedAStar_planPathThroughPolytopes(mud, startXY, finishXY, 'straight through', FigNum=-1);
[routeCorners, costCorners] = fcn_BoundedAStar_planPathThroughPolytopes(mud, startXY, finishXY, 'through at vertices', FigNum=-1);
[routeEither,  costEither]  = fcn_BoundedAStar_planPathThroughPolytopes(mud, startXY, finishXY, 'through or around', FigNum=-1);

% The last mode again, where crossing costs much more
deepMud = fcn_MapGen_polytopesSetCosts(mud, highCost, -1);
[routeEitherDeep, costEitherDeep] = fcn_BoundedAStar_planPathThroughPolytopes(deepMud, startXY, finishXY, 'through or around', FigNum=-1);

% What the drawing function needs: the map, and one route per mode
sceneData.Start = startXY;
sceneData.Finish = finishXY;
sceneData.Obstacle = mud.vertices;
sceneData.Names  = {'legacy (around)', 'straight through', 'through at vertices', 'through or around', 'through or around'};
sceneData.Routes = {routeAround, routeThrough, routeCorners, routeEither, routeEitherDeep};
sceneData.Colors = {[0 0 1], [0.85 0.33 0.1], [0.5 0 0.6], [0 0.5 0.5], [0 0.5 0.5]};

%% The panels: one per step of the story
% Each panel names the routes it shows, and whether the crossing is costly.
% Each is drawn from scratch, so any panel can be shown again.
drawRoutes = @(whichRoutes, isDeep) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, whichRoutes, isDeep);
drawEither = @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, 3+stepIndex, stepIndex==2);
panels = [ ...
	fcn_INTERNAL_makePanel({'Panel 1 (goal): get to the finish at the lowest cost. The obstacle can be crossed, but that is harder'}, ...
	1, secondsPerStep, drawRoutes([], false)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 2 (setup): the obstacle has a cost of %.1f: 1 m inside it costs as much as %.1f m outside', lowCost, 1+lowCost)}, ...
	1, secondsPerStep, drawRoutes([], false)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 3: mode "legacy" never crosses an obstacle. It goes around, for a cost of %.1f', costAround)}, ...
	1, secondsPerStep, drawRoutes(1, false)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 4: mode "straight through" never turns. Its cost is %.1f', costThrough)}, ...
	1, secondsPerStep, drawRoutes(2, false)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 5: mode "through at vertices" may cross, but goes in and out only at corners: %.1f', costCorners)}, ...
	1, secondsPerStep, drawRoutes(3, false)); ...
	fcn_INTERNAL_makePanel({'Panel 6: mode "through or around" takes the cheaper one of going straight and going all around'; ...
	sprintf('Cost %.1f: straight, for %.1f in all. Then cost %.0f: around, for %.1f', lowCost, costEither, highCost, costEitherDeep)}, ...
	2, 2*secondsPerStep, drawEither); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 7 (summary): around %.1f, through at corners %.1f, straight through %.1f', costAround, costCorners, costThrough); ...
	'Notice: which mode is best depends on the cost of the obstacle, and on whether the real vehicle can cross it at all.'; ...
	['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.']}, ...
	1, secondsPerStep, drawRoutes([1 2 3], false))];

%% Play the panels
fcn_BoundedAStar_demoPanels(panels, Goal=goalText, FigureTag='script_demo_BoundedAStar_plannerModes', StartPanel=startPanel);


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

%% fcn_INTERNAL_drawScene
function stepLines = fcn_INTERNAL_drawScene(demoAxes, sceneData, whichRoutes, isDeep)
% Draws the obstacle, darker where crossing costs much, then the chosen
% routes, then the start and finish
stepLines = {};
grid(demoAxes,'on');
axis(demoAxes,'equal');
xlim(demoAxes,[-8 108]);
ylim(demoAxes,[0 100]);
xlabel(demoAxes,'x');
ylabel(demoAxes,'y');
if isDeep
	fillStrength = 0.9;
	obstacleName = 'Obstacle, high cost';
else
	fillStrength = 0.3;
	obstacleName = 'Obstacle, low cost';
end
patch(demoAxes, 'XData', sceneData.Obstacle(:,1), 'YData', sceneData.Obstacle(:,2), ...
	'FaceColor', [0.6 0.45 0.25], 'FaceAlpha', fillStrength, 'EdgeColor', [0.4 0.3 0.15], 'LineWidth', 2, 'DisplayName', obstacleName);
for ith_route = whichRoutes
	thisRoute = sceneData.Routes{ith_route};
	plot(demoAxes, thisRoute(:,1), thisRoute(:,2), '.-', 'Color', sceneData.Colors{ith_route}, ...
		'LineWidth', 3, 'MarkerSize', 20, 'DisplayName', sceneData.Names{ith_route});
end
plot(demoAxes, sceneData.Start(1), sceneData.Start(2), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0 0.6 0], 'MarkerEdgeColor', 'k', 'DisplayName', 'Start');
plot(demoAxes, sceneData.Finish(1), sceneData.Finish(2), 's', 'MarkerSize', 11, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'DisplayName', 'Finish');
legend(demoAxes); % fcn_BoundedAStar_demoPanels places it under the plot
end % Ends fcn_INTERNAL_drawScene
