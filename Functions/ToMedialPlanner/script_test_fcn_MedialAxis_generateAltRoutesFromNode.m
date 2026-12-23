% script_test_fcn_MedialAxis_generateAltRoutesFromNode
% Tests: fcn_MedialAxis_generateAltRoutesFromNode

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

%% DEMO case: three ways out of the junction on the left
shrunk_polytopes = fcn_INTERNAL_fourBoxPolytopes;
[adjacency_matrix, triangle_chains, nodes, xcc, ycc, tr] = fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains(shrunk_polytopes, 0.5, 0);
[adjacency_matrix, triangle_chains, nodes] = fcn_MedialAxis_pruneGraph(adjacency_matrix, triangle_chains, nodes, xcc, ycc, shrunk_polytopes, 0);
[triangle_chains, max_side_lengths_per_tri] = fcn_MedialAxis_addCostsToTriangleChains(triangle_chains, nodes, xcc, ycc, tr, shrunk_polytopes, 0);
finish_xy = [7.5 5];
[adjacency_matrix, triangle_chains, nodes, finish_closest_tri, finish_closest_node] = fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains(finish_xy, adjacency_matrix, triangle_chains, nodes, xcc, ycc, max_side_lengths_per_tri);

% The junction on the left, where the middle corridor meets the outer one
kept = find(~isnan(nodes));
[~, nearest] = min(hypot(xcc(nodes(kept))-0.5, ycc(nodes(kept))-5));
idx_of_start_node = kept(nearest);

[alternate_routes, ~, ~, smallest_corridors, route_lengths] = fcn_MedialAxis_generateAltRoutesFromNode(idx_of_start_node, adjacency_matrix, triangle_chains, nodes, xcc, ycc, finish_xy, finish_closest_tri, finish_closest_node, 1, 0, []);

assert(length(alternate_routes)==3);
for ith_route = 1:3
    route = alternate_routes{ith_route};
    assert(hypot(route(1,1)-0.5,route(1,2)-5)<0.5);
    assert(isequal(route(end,:),finish_xy));
    assert(abs(route_lengths(ith_route)-sum(vecnorm(diff(route),2,2)))<1e-9);
end
% The shortest goes through the middle: about 7 long. The two around are longer
sortedLengths = sort(route_lengths);
assert(sortedLengths(1)>=7-0.5 && sortedLengths(1)<8);
assert(sortedLengths(2)>14);
assert(all(smallest_corridors>=1)); % no corridor is narrower than 1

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

% (none yet)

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

function shrunk_polytopes = fcn_INTERNAL_fourBoxPolytopes
% The same map as polytopes, with the room first
[polytope_vertices, boundary_verts] = fcn_INTERNAL_fourBoxes;
all_vertices = [{boundary_verts}, polytope_vertices];
for ith_poly = length(all_vertices):-1:1
    polytopes(ith_poly).vertices = all_vertices{ith_poly}([1:end 1],:); % close the shape
end
shrunk_polytopes = fcn_MapGen_polytopesFillFieldsFromVertices(polytopes);
end % Ends fcn_INTERNAL_fourBoxPolytopes
