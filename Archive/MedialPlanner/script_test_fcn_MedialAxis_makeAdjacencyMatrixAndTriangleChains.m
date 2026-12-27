% script_test_fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains
% Tests: fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains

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

%% DEMO case: four boxes in a room
shrunk_polytopes = fcn_INTERNAL_fourBoxPolytopes; % the room is the first polytope
resolution_scale = 0.5; % smaller: more triangles
flag_do_plot = 0;

[adjacency_matrix, triangle_chains, nodes, xcc, ycc, tr] = fcn_MedialAxis_makeAdjacencyMatrixAndTriangleChains(shrunk_polytopes, resolution_scale, flag_do_plot);

Nnodes = length(nodes);
assert(isequal(size(adjacency_matrix),[Nnodes Nnodes]));
assert(isequal(adjacency_matrix,adjacency_matrix')); % joined both ways
assert(length(xcc)==size(tr.ConnectivityList,1) && length(ycc)==length(xcc));
for ith_chain = 1:size(triangle_chains,1)
    chain = triangle_chains{ith_chain,3};
    assert(chain(1)  ==nodes(triangle_chains{ith_chain,1})); % starts at its first node
    assert(chain(end)==nodes(triangle_chains{ith_chain,2})); % ends at its second node
end

% The middle corridor from left to right has its center line at y = 5
allTriangles = unique([triangle_chains{:,3}]);
x = xcc(allTriangles); y = ycc(allTriangles);
inCorridor = x>1.2 & x<4.3 & abs(y-5)<0.5;
assert(nnz(inCorridor)>=2);
assert(max(abs(y(inCorridor)-5))<1e-9);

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
