% script_test_fcn_Visibility_3dEdgesThroughObstacles
% Tests: fcn_Visibility_3dEdgesThroughObstacles

% REVISION HISTORY:
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of this test, with answers worked out by hand

% TO DO:
% - (none)

%% Set up the workspace
close all

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Demos of code: figures start with 1
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% DEMO case: edges around and through a box that stands still
figNum = 10001;
fprintf(1,'Figure: %.0f: DEMO case, edges around and through a box\n',figNum);

% A square box from (40,40) to (60,60), there from time 0 to 20
[timeSpacePolytopes, allSurfels] = fcn_INTERNAL_makeObstacle([40 40; 60 40; 60 60; 40 60],[0 0]);

% Each row is a point: x, y, time
edgeStarts = [
    0  0  0      % passes in front of the box
    0  50 0      % goes in at the left side and out at the right side
    40 40 0      % from corner to opposite corner: the diagonal
    20 20 0      % meets the corner (40,40) at time 5, and goes on inside
    20 20 0      % stops at that corner
    40 40 0];    % along a side
edgeEnds = [
    100 20 20
    100 50 20
    60  60 5
    60  60 10
    40  40 5
    60  40 7];

isThrough = fcn_Visibility_3dEdgesThroughObstacles(edgeStarts, edgeEnds, allSurfels, timeSpacePolytopes, FigNum=figNum);

assert(isequal(isThrough,logical([0; 1; 1; 1; 0; 0])));
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: a box that moves
% The box moves 20 to the right in 20 seconds
[timeSpacePolytopes, allSurfels] = fcn_INTERNAL_makeObstacle([40 40; 60 40; 60 60; 40 60],[20 0]);
edgeStarts = [
    50 50 0       % waits at (50,50): inside at the start, until the left side passes at time 10
    65 50 0       % waits at (65,50): the box arrives at time 5
    65 50 0       % leaves before the box arrives
    40 40 0];     % rides along with a corner
edgeEnds = [
    50 50 20
    65 50 20
    65 50 4
    60 40 20];
isThrough = fcn_Visibility_3dEdgesThroughObstacles(edgeStarts, edgeEnds, allSurfels, timeSpacePolytopes);
assert(isequal(isThrough,logical([1; 1; 0; 0])));

%% TEST case: an obstacle with a notch (concave)
% A U shape, open at the top: the notch is from x = 45 to 55, above y = 45
[timeSpacePolytopes, allSurfels] = fcn_INTERNAL_makeObstacle([40 40; 60 40; 60 60; 55 60; 55 45; 45 45; 45 60; 40 60],[0 0]);
edgeStarts = [
    50 70 0       % down into the notch, and stops there
    50 70 0       % the same, but goes on through the bottom
    45 60 0       % across the opening, from corner to corner
    40 60 0       % from the outer corner to the notch's bottom corner, inside the left arm
    45 45 0];     % diagonally through the notch, from corner to corner
edgeEnds = [
    50 46 10
    50 30 10
    55 60 10
    45 45 10
    55 60 10];
isThrough = fcn_Visibility_3dEdgesThroughObstacles(edgeStarts, edgeEnds, allSurfels, timeSpacePolytopes);
assert(isequal(isThrough,logical([0; 1; 0; 1; 0])));

%% TEST case: two obstacles, and no edges
[firstPolytope, firstSurfels]   = fcn_INTERNAL_makeObstacle([40 40; 60 40; 60 60; 40 60],[0 0]);
[secondPolytope, secondSurfels] = fcn_INTERNAL_makeObstacle([0 0; 10 0; 5 10],[0 0]);
timeSpacePolytopes = [firstPolytope, secondPolytope];
allSurfels = [firstSurfels; secondSurfels];
isThrough = fcn_Visibility_3dEdgesThroughObstacles([0 0 0; 0 20 0], [5 10 5; 100 20 20], allSurfels, timeSpacePolytopes);
assert(isequal(isThrough,[false; false])); % along a side of the triangle; between both
isThrough = fcn_Visibility_3dEdgesThroughObstacles([5 -5 0], [5 10 5], allSurfels, timeSpacePolytopes);
assert(isThrough);                         % up through the triangle
isThrough = fcn_Visibility_3dEdgesThroughObstacles(zeros(0,3), zeros(0,3), allSurfels, timeSpacePolytopes);
assert(isempty(isThrough));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Fast mode tests: figures start with 8
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% FAST case: empty figure number, and -1, give the same answer and no figure
close all
[timeSpacePolytopes, allSurfels] = fcn_INTERNAL_makeObstacle([40 40; 60 40; 60 60; 40 60],[0 0]);
isThroughEmpty = fcn_Visibility_3dEdgesThroughObstacles([0 50 0; 0 0 0], [100 50 20; 100 20 20], allSurfels, timeSpacePolytopes, FigNum=[]);
isThroughFast  = fcn_Visibility_3dEdgesThroughObstacles([0 50 0; 0 0 0], [100 50 20; 100 20 20], allSurfels, timeSpacePolytopes, FigNum=-1);
assert(isequal(isThroughEmpty,[true; false]));
assert(isequal(isThroughFast,isThroughEmpty));
assert(isempty(findall(groot,'Type','figure')));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Bug cases: figures start with 9
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Bugs B012 and B013 are tested where they were found: in the tests of
% fcn_Visibility_3dGraphAddPoints and fcn_Visibility_3dGraphGlobal

%% Fail conditions
if 1==0
    % The ends must have the same size as the starts
    fcn_Visibility_3dEdgesThroughObstacles([0 0 0; 1 1 1], [1 1 1], allSurfels, timeSpacePolytopes);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

function [timeSpacePolytope, surfels] = fcn_INTERNAL_makeObstacle(corners, movement)
% One obstacle from time 0 to 20, which moves by [dx dy] in that time. Only its
% walls are made: a point at the very start or end of time is on no wall
finalTime = 20;
Ncorners = size(corners,1);
ids = (1:Ncorners)';
later = corners + movement;
timeSpacePolytope.vertices = [corners, zeros(Ncorners,1), ids; later, finalTime*ones(Ncorners,1), ids];
next = [2:Ncorners 1]';
first  = [corners, zeros(Ncorners,1)];
last   = [later, finalTime*ones(Ncorners,1)];
surfels = [first, first(next,:), last(next,:); first, last(next,:), last]; % two triangles per wall
end % Ends fcn_INTERNAL_makeObstacle
