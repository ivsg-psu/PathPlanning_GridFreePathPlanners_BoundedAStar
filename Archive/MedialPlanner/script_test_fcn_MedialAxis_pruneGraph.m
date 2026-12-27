% script_test_fcn_MedialAxis_pruneGraph
% Tests: fcn_MedialAxis_pruneGraph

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

%% DEMO case: through nodes and dead ends are both removed
% Nodes 1 to 4 are all joined to each other, except 1 and 3. Node 5 lies
% between 1 and 3, so it offers no choice (a through node)
nodes = (1:5)';
pairs = [1 2; 1 4; 2 3; 2 4; 3 4; 1 5; 5 3];
pairs = [pairs; fliplr(pairs)];
adjacency_matrix = eye(5);
adjacency_matrix(sub2ind([5 5],pairs(:,1),pairs(:,2))) = 1;
triangle_chains = [num2cell(pairs), num2cell(pairs,2)]; % each chain is just its two ends
% Add node 6, a dead end at node 2
nodes = [nodes; 6];
adjacency_matrix(6,6) = 1; adjacency_matrix(2,6) = 1; adjacency_matrix(6,2) = 1;
triangle_chains = [triangle_chains; {2, 6, [2 6]; 6, 2, [6 2]}];
xcc = (1:6)'; ycc = zeros(6,1); % only used for plots

[adjacency_matrix, triangle_chains, nodes] = fcn_MedialAxis_pruneGraph(adjacency_matrix, triangle_chains, nodes, xcc, ycc, []);

assert(isequaln(nodes,[1; 2; 3; 4; nan; nan]));
assert(isequal(adjacency_matrix(1:4,1:4),ones(4)));
assert(nnz(adjacency_matrix(5:6,:))==0 && nnz(adjacency_matrix(:,5:6))==0);
isKept = ~cellfun(@isempty,triangle_chains(:,3));
assert(nnz(isKept)==12); % six pairs of nodes, in both directions

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: a graph without anything to remove stays the same
nodes = (1:4)';
[to, from] = find(~eye(4));
triangle_chains = [num2cell([from to]), num2cell([from to],2)];
[new_matrix, new_chains, new_nodes] = fcn_MedialAxis_pruneGraph(ones(4), triangle_chains, nodes, (1:4)', zeros(4,1), []);
assert(isequal(new_matrix,ones(4)));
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
