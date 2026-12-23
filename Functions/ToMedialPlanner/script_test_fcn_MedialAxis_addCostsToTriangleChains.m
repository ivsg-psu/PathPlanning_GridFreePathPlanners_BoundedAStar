% script_test_fcn_MedialAxis_addCostsToTriangleChains
% Tests: fcn_MedialAxis_addCostsToTriangleChains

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

%% DEMO case: width and length of a chain of two triangles
% A rectangle of 2 by 1, cut into two triangles: the longest side of both is
% its diagonal
tr = triangulation([1 2 3; 2 4 3],[0 0; 2 0; 0 1; 2 1]);
% The centers are set by hand, 5 apart (3-4-5)
xcc = [0; 3];
ycc = [0; 4];
nodes = [1; 2];
triangle_chains = {1, 2, [1 2]; 2, 1, [2 1]};

[triangle_chains, max_side_lengths_per_tri] = fcn_MedialAxis_addCostsToTriangleChains(triangle_chains, nodes, xcc, ycc, tr, []);

assert(max(abs(max_side_lengths_per_tri-sqrt(5)))<1e-12);
assert(max(abs([triangle_chains{:,4}]-sqrt(5)))<1e-12); % corridor width
assert(max(abs([triangle_chains{:,5}]-5))<1e-12);       % length

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Tests: figures start with 2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% TEST case: a chain that was removed gets NaN
tr = triangulation([1 2 3; 2 4 3],[0 0; 2 0; 0 1; 2 1]);
triangle_chains = {1, 2, [1 2]; 2, 1, []};
triangle_chains = fcn_MedialAxis_addCostsToTriangleChains(triangle_chains, [1; 2], [0; 3], [0; 4], tr, []);
assert(~isnan(triangle_chains{1,4}));
assert(isnan(triangle_chains{2,4}) && isnan(triangle_chains{2,5}));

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
