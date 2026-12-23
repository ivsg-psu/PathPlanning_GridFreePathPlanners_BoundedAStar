% script_test_fcn_MedialAxis_replanWrapper
% Tests: fcn_MedialAxis_replanWrapper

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

%% DEMO case: a blocked corridor, and the way around it
fig_num = 10001;
global denylist_route_chain_ids % the functions keep blocked corridors in this variable
denylist_route_chain_ids = [];   % forget those of earlier runs
[polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes;
finish_xy = [7.5 5];
first_route = fcn_MedialAxis_plannerWrapper(polytope_vertices, [0.5 2.5], finish_xy, boundary_verts, 0, 1);

% At (3.5, 5), in the middle corridor, the vehicle finds the way ahead blocked
replan_point = [3.5 5];
[route_full, route_length] = fcn_MedialAxis_replanWrapper(replan_point, finish_xy, 0, 1);

figure(fig_num); clf; hold on; axis equal;
cellfun(@(v) fill(v(:,1),v(:,2),[0.7 0.7 1]), polytope_vertices);
plot(first_route(:,1),first_route(:,2),'k-','LineWidth',2);
plot(route_full(:,1),route_full(:,2),'g--','LineWidth',2);

assert(isequal(route_full(1,:),replan_point));
assert(isequal(route_full(end,:),finish_xy));
assert(fcn_INTERNAL_staysOutOfBlockedPart(route_full));
assert(route_length>19 && route_length<21); % back, around one box, and on

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% (none yet)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Fast mode tests: figures start with 8
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% (none: see TO DO)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Bug cases: figures start with 9
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% BUG case: the first route started inside the blocked corridor (B010)
% The new route went back to the junction and through the blocked corridor
global denylist_route_chain_ids
denylist_route_chain_ids = [];
[polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes;
fcn_MedialAxis_plannerWrapper(polytope_vertices, [2.5 5], [7.5 5], boundary_verts, 0, 1);
[route_full, route_length] = fcn_MedialAxis_replanWrapper([3.5 5], [7.5 5], 0, 1);
assert(fcn_INTERNAL_staysOutOfBlockedPart(route_full));
assert(route_length>19 && route_length<21);

%% BUG case: replanning at a junction (B009)
global denylist_route_chain_ids
denylist_route_chain_ids = [];
[polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes;
fcn_MedialAxis_plannerWrapper(polytope_vertices, [0.5 2.5], [7.5 5], boundary_verts, 0, 1);
route_full = fcn_MedialAxis_replanWrapper([0.6 5], [7.5 5], 0, 1);
assert(fcn_INTERNAL_staysOutOfBlockedPart(route_full));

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

function isOut = fcn_INTERNAL_staysOutOfBlockedPart(route)
% True if no leg of the route crosses the line x = 4.2 in the middle corridor,
% which is ahead of the point where the way was blocked
isOut = true;
for ith_leg = 1:size(route,1)-1
    x = route(ith_leg:ith_leg+1,1); y = route(ith_leg:ith_leg+1,2);
    if (x(1)-4.2)*(x(2)-4.2)<=0 && x(1)~=x(2)
        yThere = interp1(x,y,4.2);
        if abs(yThere-5)<0.5, isOut = false; end
    end
end
end % Ends fcn_INTERNAL_staysOutOfBlockedPart
