% script_test_fcn_MedialAxis_removeThroughNodes
% Tests: fcn_MedialAxis_removeThroughNodes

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

%% DEMO case: a node between two others is replaced by one longer chain
% Nodes 1 to 4 are all joined to each other, except 1 and 3. Node 5 lies
% between 1 and 3, so it offers no choice (a through node)
nodes = (1:5)';
pairs = [1 2; 1 4; 2 3; 2 4; 3 4; 1 5; 5 3];
pairs = [pairs; fliplr(pairs)];
adjacency_matrix = eye(5);
adjacency_matrix(sub2ind([5 5],pairs(:,1),pairs(:,2))) = 1;
triangle_chains = [num2cell(pairs), num2cell(pairs,2)]; % each chain is just its two ends
max_branching_factor = sum(adjacency_matrix,2)-1;

[adjacency_matrix, triangle_chains, nodes] = fcn_MedialAxis_removeThroughNodes(adjacency_matrix, triangle_chains, nodes, max_branching_factor);

% Node 5 is gone, and all other nodes are joined
assert(isequaln(nodes,[1; 2; 3; 4; nan]));
assert(isequal(adjacency_matrix,[ones(4) zeros(4,1); zeros(1,5)]));
% The new chains go through triangle 5
isKept = ~cellfun(@isempty,triangle_chains(:,3));
from = [triangle_chains{:,1}]'; to = [triangle_chains{:,2}]';
assert(isequal(triangle_chains{isKept & from==1 & to==3, 3},[1 5 3]));
assert(isequal(triangle_chains{isKept & from==3 & to==1, 3},[3 5 1]));
assert(~any(isKept & (from==5 | to==5)));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: a node with two ways to the same neighbor is kept
% Node 1 has neighbors 2 and 3, and two different chains to node 2, so it
% does offer a choice
nodes = (1:4)';
pairs = [1 2; 1 2; 1 3; 2 3; 2 4; 3 4];
pairs = [pairs; fliplr(pairs)];
adjacency_matrix = eye(4);
adjacency_matrix(sub2ind([4 4],pairs(:,1),pairs(:,2))) = 1;
adjacency_matrix(4,4) = 1;
triangle_chains = [num2cell(pairs), num2cell(pairs,2)];
max_branching_factor = sum(adjacency_matrix,2)-1;
max_branching_factor(4) = 3; % look at node 1 only
[~, ~, new_nodes] = fcn_MedialAxis_removeThroughNodes(adjacency_matrix, triangle_chains, nodes, max_branching_factor);
assert(new_nodes(1)==1);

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
