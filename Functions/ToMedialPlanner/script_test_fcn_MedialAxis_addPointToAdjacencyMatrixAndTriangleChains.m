% script_test_fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains
% Tests: fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains

% REVISION HISTORY:
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of this test, with answers worked out by hand
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - This script has the full name of its function (69 characters) now, so that a
%   % search by name finds it

% TO DO:
% - The function has no fast mode, so there are no FAST cases

%% Set up the workspace
close all

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Demos of code: figures start with 1
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% DEMO case: a point beside the middle of a corridor
% One corridor along the x-axis: five triangles, with a node at each end
xcc = (0:4)';
ycc = zeros(5,1);
nodes = [1; 5];
adjacency_matrix = ones(2);
triangle_chains = {1, 2, 1:5, 1, 4; 2, 1, 5:-1:1, 1, 4};
max_side_lengths_per_tri = ones(5,1);
point_xy = [2.1 1]; % nearest to triangle 3, at (2,0)

[adjacency_matrix, triangle_chains, nodes, point_closest_tri, point_closest_node] = fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains(point_xy, adjacency_matrix, triangle_chains, nodes, xcc, ycc, max_side_lengths_per_tri);

assert(point_closest_tri==3);
assert(point_closest_node==3);
assert(isequal(nodes,[1; 5; 3]));
assert(isequal(adjacency_matrix,ones(3)));
assert(size(triangle_chains,1)==6); % four new chains, from and to both ends
assert(isequal([triangle_chains{3:6,5}],[2 2 2 2])); % each half is 2 long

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

%% BUG case: a point nearest to an existing node adds nothing (B009)
xcc = (0:4)';
ycc = zeros(5,1);
nodes = [1; 5];
triangle_chains = {1, 2, 1:5, 1, 4; 2, 1, 5:-1:1, 1, 4};

[new_matrix, new_chains, new_nodes, point_closest_tri, point_closest_node] = fcn_MedialAxis_addPointToAdjacencyMatrixAndTriangleChains([4.2 1], ones(2), triangle_chains, nodes, xcc, ycc, ones(5,1));

assert(point_closest_tri==5);
assert(point_closest_node==2); % one node, not two
assert(isequal(new_nodes,nodes));
assert(isequal(new_matrix,ones(2)));
assert(isequal(new_chains,triangle_chains));

%% Fail conditions
if 1==0
    % (none yet)
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% (none yet)
