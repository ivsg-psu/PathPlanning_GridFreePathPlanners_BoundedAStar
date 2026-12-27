% script_test_fcn_MedialAxis_plannerWrapper
% Tests: fcn_MedialAxis_plannerWrapper

% REVISION HISTORY:
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of this test, with answers worked out by hand

% TO DO:
% - The function has no fast mode, so there are no FAST cases

%% Set up the workspace
close all

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Demos of code: figures start with 1
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% DEMO case: straight through the middle of four boxes
fig_num = 10001;
[polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes;
start_xy  = [2.5 5];
finish_xy = [7.5 5];
min_corridor_width = 0; % every corridor is allowed
length_cost_weight = 1; % the shortest route

[route_full, route_length, route_choke] = fcn_MedialAxis_plannerWrapper(polytope_vertices, start_xy, finish_xy, boundary_verts, min_corridor_width, length_cost_weight);

figure(fig_num); clf; hold on; axis equal;
cellfun(@(v) fill(v(:,1),v(:,2),[0.7 0.7 1]), polytope_vertices);
plot(route_full(:,1),route_full(:,2),'k-','LineWidth',2);

assert(isequal(route_full(1,:),start_xy));
assert(isequal(route_full(end,:),finish_xy));
assert(max(abs(route_full(:,2)-5))<1e-9); % on the center line
% The way is 5 long. The planner first goes to the nearest triangle center, at
% both ends, which adds less than 1
assert(route_length>=5 && route_length<6);
% The corridor is 1 wide; the estimate is the longest side of a triangle in it
assert(route_choke>=1 && route_choke<1.5);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: no corridor is wide enough
[polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes;
flagWasRefused = false;
try
    fcn_MedialAxis_plannerWrapper(polytope_vertices, [2.5 5], [7.5 5], boundary_verts, 20, 1);
catch ME
    flagWasRefused = contains(ME.message,'not connected');
end
assert(flagWasRefused);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Fast mode tests: figures start with 8
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% (none: see TO DO)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Bug cases: figures start with 9
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% BUG case: the start is at a junction of corridors (B009)
[polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes;
[route_full, route_length] = fcn_MedialAxis_plannerWrapper(polytope_vertices, [0.5 5], [7.5 5], boundary_verts, 0, 1);
assert(isequal(route_full(1,:),[0.5 5]));
assert(route_length>=7 && route_length<8);

%% Fail conditions
if 1==0
    % (none yet)
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

function [polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes
% Four square boxes in a square room. Every corridor is 1 wide, and the two
% middle ones cross at (5,5)
box = [0 0; 3.5 0; 3.5 3.5; 0 3.5];
polytope_vertices = {box+[1 1], box+[5.5 1], box+[1 5.5], box+[5.5 5.5]};
boundary_verts = [0 0; 10 0; 10 10; 0 10];
end % Ends fcn_INTERNAL_fourBoxes
