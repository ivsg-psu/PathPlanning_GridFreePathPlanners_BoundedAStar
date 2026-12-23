% script_test_fcn_MedialAxis_removeDeadEnds
% Tests: fcn_MedialAxis_removeDeadEnds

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

%% DEMO case: a node with one neighbor is removed
% Three nodes in a row: 1 - 2 - 3. Nodes 1 and 3 are dead ends
adjacency_matrix = [1 1 0; 1 1 1; 0 1 1];
triangle_chains = {1, 2, [10 11 12]; 2, 1, [12 11 10]; 2, 3, [12 13]; 3, 2, [13 12]};
nodes = [10; 12; 13];
max_branching_factor = [1; 2; 1]; % number of neighbors of each node

[adjacency_matrix, triangle_chains, nodes] = fcn_MedialAxis_removeDeadEnds(adjacency_matrix, triangle_chains, nodes, max_branching_factor);

assert(isequal(adjacency_matrix,[0 0 0; 0 1 0; 0 0 0]));
assert(isequaln(nodes,[nan; 12; nan]));
assert(isequal(size(triangle_chains),[4 3]));          % the rows stay ...
assert(all(cellfun(@isempty,triangle_chains(:,3))));   % ... but the chains are empty

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: without dead ends, nothing changes
adjacency_matrix = ones(3);
triangle_chains = {1, 2, [1 2]; 2, 1, [2 1]; 2, 3, [2 3]; 3, 2, [3 2]; 1, 3, [1 3]; 3, 1, [3 1]};
nodes = [1; 2; 3];
[new_matrix, new_chains, new_nodes] = fcn_MedialAxis_removeDeadEnds(adjacency_matrix, triangle_chains, nodes, [2; 2; 2]);
assert(isequal(new_matrix,adjacency_matrix));
assert(isequal(new_chains,triangle_chains));
assert(isequal(new_nodes,nodes));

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

% (none yet)
