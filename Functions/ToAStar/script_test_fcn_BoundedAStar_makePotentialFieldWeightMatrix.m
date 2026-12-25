% script_test_fcn_BoundedAStar_makePotentialFieldWeightMatrix
% tests fcn_BoundedAStar_makePotentialFieldWeightMatrix

% REVISION HISTORY:
% As: script_test_fcn_make_potential_field_weight_matrix
% 2023_12_07 by Steve Harnett
% - Wrote the code (date of its first commit)
%
% As: script_test_fcn_BoundedAStar_makePotentialFieldWeightMatrix
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed after the present function, which it calls now
% - Checks answers that are known exactly; it only printed numbers before

% TO-DO:
% - (nothing)

%% Set up the workspace
close all

%% Code demos start here
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%   _____                              ____   __    _____          _
%  |  __ \                            / __ \ / _|  / ____|        | |
%  | |  | | ___ _ __ ___   ___  ___  | |  | | |_  | |     ___   __| | ___
%  | |  | |/ _ \ '_ ` _ \ / _ \/ __| | |  | |  _| | |    / _ \ / _` |/ _ \
%  | |__| |  __/ | | | | | (_) \__ \ | |__| | |   | |___| (_) | (_| |  __/
%  |_____/ \___|_| |_| |_|\___/|___/  \____/|_|    \_____\___/ \__,_|\___|
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Demos%20Of%20Code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 1

close all;
fprintf(1,'Figure: 1XXXXXX: DEMO cases\n');

%% DEMO case: the work along the edges between three points
figNum = 10001;
titleString = sprintf('DEMO case: the work along the edges between three points');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

all_pts = [2.2 3 0; 5.2 3 0; 2.2 7 1]; % each row is a point: x, y and t
vgraph  = ones(3);                     % every point sees every other point

weight_matrix = fcn_BoundedAStar_makePotentialFieldWeightMatrix(vgraph, all_pts, 'numeric');

% Check variable types
assert(isnumeric(weight_matrix));

% Check variable sizes
assert(isequal(size(weight_matrix),[3 3]));

% Check variable values. Point 1 is the center of the field. Going out from it
% takes work, coming back gives it back; a point to itself stays 1
assert(weight_matrix(1,2)>0 && weight_matrix(2,1)<0);
assert(isequal(diag(weight_matrix),[1; 1; 1]));

%% Test cases start here. These are very simple, usually trivial
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  _______ ______  _____ _______ _____
% |__   __|  ____|/ ____|__   __/ ____|
%    | |  | |__  | (___    | | | (___
%    | |  |  __|  \___ \   | |  \___ \
%    | |  | |____ ____) |  | |  ____) |
%    |_|  |______|_____/   |_| |_____/
%
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=TESTS
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 2

close all;
fprintf(1,'Figure: 2XXXXXX: TEST mode cases\n');

%% TEST case: both methods against the exact answer
figNum = 20001;
fprintf(1,'Figure %.0f: TEST case: both methods against the exact answer\n',figNum);

% The field is the slope of the potential ((x-2.2)^2 + (y-3)^2)/2, so the work
% from one point to another is exactly the difference of their potentials
rng(1);
Npoints = 4;
all_pts = 5*rand(Npoints,3);
potential = ((all_pts(:,1)-2.2).^2 + (all_pts(:,2)-3).^2)/2;
exactWork = potential' - potential;     % row i, column j: from i to j
exactWork(1:Npoints+1:end) = 1;         % a point to itself stays 1

weightsSymbolic = fcn_BoundedAStar_makePotentialFieldWeightMatrix(ones(Npoints), all_pts, 'symbolic');
assert(max(abs(weightsSymbolic - exactWork),[],'all')<1e-9);

% The numeric method takes the field at the end of each of its 20 steps, not in
% the middle. That adds 0.025 times the squared x-y length of the edge
squaredLengths = (all_pts(:,1)-all_pts(:,1)').^2 + (all_pts(:,2)-all_pts(:,2)').^2;
weightsNumeric = fcn_BoundedAStar_makePotentialFieldWeightMatrix(ones(Npoints), all_pts, 'numeric');
assert(max(abs(weightsNumeric - (exactWork + 0.025*squaredLengths)),[],'all')<1e-9);

%% TEST case: where there is no edge, the weight stays 1
figNum = 20002;
fprintf(1,'Figure %.0f: TEST case: where there is no edge, the weight stays 1\n',figNum);

all_pts = [2.2 3 0; 5.2 3 0; 2.2 7 1];
vgraph  = [1 1 0; 0 1 0; 0 0 1]; % only point 1 sees another point, point 2
weight_matrix = fcn_BoundedAStar_makePotentialFieldWeightMatrix(vgraph, all_pts, 'numeric');

% From the center, 3 out: 3^2/2 is exact, plus 0.025*3^2
assert(abs(weight_matrix(1,2) - (4.5+0.225))<1e-9);
weight_matrix(1,2) = 1;
assert(isequal(weight_matrix,ones(3)));


%% Fast Mode Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ______        _     __  __           _        _______        _
% |  ____|      | |   |  \/  |         | |      |__   __|      | |
% | |__ __ _ ___| |_  | \  / | ___   __| | ___     | | ___  ___| |_ ___
% |  __/ _` / __| __| | |\/| |/ _ \ / _` |/ _ \    | |/ _ \/ __| __/ __|
% | | | (_| \__ \ |_  | |  | | (_) | (_| |  __/    | |  __/\__ \ |_\__ \
% |_|  \__,_|___/\__| |_|  |_|\___/ \__,_|\___|    |_|\___||___/\__|___/
%
%
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Fast%20Mode%20Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 8

% (none: this function has no fast mode, since it neither checks nor plots)

%% BUG cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ____  _    _  _____
% |  _ \| |  | |/ ____|
% | |_) | |  | | |  __    ___ __ _ ___  ___  ___
% |  _ <| |  | | | |_ |  / __/ _` / __|/ _ \/ __|
% | |_) | |__| | |__| | | (_| (_| \__ \  __/\__ \
% |____/ \____/ \_____|  \___\__,_|___/\___||___/
%
% See: http://patorjk.com/software/taag/#p=display&v=0&f=Big&t=BUG%20cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% All bug case figures start with the number 9

% (none)

%% Fail conditions
if 1==0
    % (none)
end


%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
