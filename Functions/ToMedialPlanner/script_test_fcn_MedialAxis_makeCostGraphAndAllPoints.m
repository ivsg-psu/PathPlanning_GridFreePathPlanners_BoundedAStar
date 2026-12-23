% script_test_fcn_MedialAxis_makeCostGraphAndAllPoints
% Tests: fcn_MedialAxis_makeCostGraphAndAllPoints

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

%% DEMO case: the cheapest chain gives the cost
% A small graph made by hand. The triangles are only numbers here, and their
% centers are at (xcc, ycc). Nodes 1 and 2 are joined twice: by a short, narrow
% chain (width 2, length 2) and by a longer, wider one (width 4, length 3)
xcc = [0; 1; 2; 3; 1];
ycc = [0; 0; 0; 0; 1];
nodes = [1; 3; 4]; % triangle number of each node
adjacency_matrix = [1 1 0; 1 1 1; 0 1 1];
triangle_chains = {
    1, 2, [1 2 3], 2, 2
    2, 1, [3 2 1], 2, 2
    1, 2, [1 5 3], 4, 3
    2, 1, [3 5 1], 4, 3
    2, 3, [3 4],   1, 1
    3, 2, [4 3],   1, 1};
w = 1;                         % 1: only length counts
min_corridor_width = 0;        % 0: every width is allowed
denylist_route_chain_ids = []; % no chain is blocked

[new_matrix, cgraph, all_pts, start, finish, best_chain_idx_matrix] = fcn_MedialAxis_makeCostGraphAndAllPoints(adjacency_matrix, triangle_chains, nodes, xcc, ycc, 1, 1, 4, 3, w, min_corridor_width, denylist_route_chain_ids);

assert(isequal(new_matrix,adjacency_matrix));
assert(isequaln(cgraph,[0 2 nan; 2 0 1; nan 1 0]));
assert(isequaln(best_chain_idx_matrix,[nan 1 nan; 2 nan 5; nan 6 nan]));
assert(isequal(all_pts,[0 0 1; 2 0 2; 3 0 3]));
assert(isequal(start,[0 0 1]));
assert(isequal(finish,[3 0 3]));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: weight, smallest width and blocked chains
% A small graph made by hand. The triangles are only numbers here, and their
% centers are at (xcc, ycc). Nodes 1 and 2 are joined twice: by a short, narrow
% chain (width 2, length 2) and by a longer, wider one (width 4, length 3)
xcc = [0; 1; 2; 3; 1];
ycc = [0; 0; 0; 0; 1];
nodes = [1; 3; 4]; % triangle number of each node
adjacency_matrix = [1 1 0; 1 1 1; 0 1 1];
triangle_chains = {
    1, 2, [1 2 3], 2, 2
    2, 1, [3 2 1], 2, 2
    1, 2, [1 5 3], 4, 3
    2, 1, [3 5 1], 4, 3
    2, 3, [3 4],   1, 1
    3, 2, [4 3],   1, 1};
% w = 0: only width counts, so the wide chain wins; its cost is 1/width
[~, cgraph, ~, ~, ~, best] = fcn_MedialAxis_makeCostGraphAndAllPoints(adjacency_matrix, triangle_chains, nodes, xcc, ycc, 1, 1, 4, 3, 0, 0, []);
assert(cgraph(1,2)==1/4 && best(1,2)==3);

% Only corridors wider than 1.5: nodes 2 and 3 are no longer joined
new_matrix = fcn_MedialAxis_makeCostGraphAndAllPoints(adjacency_matrix, triangle_chains, nodes, xcc, ycc, 1, 1, 4, 3, 1, 1.5, []);
assert(isequal(new_matrix,[1 1 0; 1 1 0; 0 0 1]));

% Chain 1 is blocked: from 1 to 2 the longer chain is used, back it is not
[~, cgraph, ~, ~, ~, best] = fcn_MedialAxis_makeCostGraphAndAllPoints(adjacency_matrix, triangle_chains, nodes, xcc, ycc, 1, 1, 4, 3, 1, 0, 1);
assert(cgraph(1,2)==3 && best(1,2)==3);
assert(cgraph(2,1)==2 && best(2,1)==2);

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
