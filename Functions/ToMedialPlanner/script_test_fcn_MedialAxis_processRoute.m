% script_test_fcn_MedialAxis_processRoute
% Tests: fcn_MedialAxis_processRoute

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

%% DEMO case: from nodes to a path of points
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
route = [0 0 1; 2 0 2; 3 0 3];                                  % x, y, node
best_chain_idx_matrix = [nan 1 nan; 2 nan 5; nan 6 nan];        % which chain to use
start_xy  = [-1 0];
finish_xy = [4 0];

[route_full, route_length, route_choke, route_triangle_chain, route_triangle_chain_ids] = fcn_MedialAxis_processRoute(route, triangle_chains, best_chain_idx_matrix, xcc, ycc, start_xy, finish_xy);

assert(isequal(route_full,[-1 0; 0 0; 1 0; 2 0; 3 0; 4 0]));
assert(abs(route_length-5)<1e-12);
assert(route_choke==1); % the narrowest of widths 2 and 1
assert(isequal(route_triangle_chain,[1 2 3 4])); % the shared node only once
assert(isequal(route_triangle_chain_ids,[1 5]));

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: two nodes that no chain joins give an error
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
flagWasRefused = false;
try
    fcn_MedialAxis_processRoute([0 0 1; 3 0 3], triangle_chains, nan(3), xcc, ycc, [-1 0], [4 0]);
catch ME
    flagWasRefused = contains(ME.message,'no triangle chain');
end
assert(flagWasRefused);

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
