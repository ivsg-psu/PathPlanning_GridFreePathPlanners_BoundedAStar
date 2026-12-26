% script_test_fcn_BoundedAStar_generateCostGraph

% a basic test of cost graph and heuristic vector generation

% Revision history
% 2025_08_06 - K. Hayes, kxh1031@psu.edu
% -- first write of script
% 2025_10_03 - K. Hayes
% -- fixed bug causing assertion failure in DEMO case 1
% 2025_10_07 - S. Brennan
% -- removed calls to fcn_algorithm_generate_cost_graph,
%    % replaced with fcn_BoundedAStar_generateCostGraph
% 2025_11_02 - S. Brennan
% -- changed fcn_BoundedAStar_polytopesGenerateAllPtsTable 
%    % to fcn_Visibility_polytopesGenerateAllPtsTable
%    % WARNING: inputs/outputs to this changed slightly. Function needs to 
%    % be rechecked
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls fcn_VGraph_polytopesGenerateAllPtsTable, the present name, and
%   % leaves the start and finish out of the points table
% - Checks sizes and three known values
% - Added BUG case 90004: points with 4 columns (bug B004)
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added BUG case 90020: a figure number (bug B020)
% - Added BUG case 90023: the switch for input checks (bug B023)
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added a TEST case: the figure number by name, and wrong inputs


% TO DO:
% -- set up fast mode tests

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
%% DEMO case: generate a cost graph and heuristic vector 
fig_num = 10001;
titleString = sprintf('DEMO case:  generate a cost graph and heuristic vector ');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Create polytope field
polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 100],[], ([100 100]), (-1));

% Trim polytopes on edge of boundary
trim_polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0.1 0.1 99.9 99.9], (-1));

% Shrink polytopes to form obstacle field
shrunk_polytopes = fcn_MapGen_polytopesShrinkEvenly(trim_polytopes, 2.5, (-1));

% Get x and y coordinates of each polytope
xvert = [shrunk_polytopes.xv];
yvert = [shrunk_polytopes.yv];
point_tot = length(xvert);

% Create start and finish points
start_xy = [0 50];
finish_xy = [100 50];
mode = 'xy spatial only';

% Make the table of all points. The cost graph wants it without the start and
% finish, which have obstacle ID -1.
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(shrunk_polytopes, start_xy, finish_xy, -1);
all_pts = all_pts(all_pts(:,4)>0,:);

% Find cost graph
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, mode);

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(cgraph));
assert(isnumeric(hvec));

% Check variable sizes
Npolys = 100;
assert(isequal(Npolys,length(polytopes)));
Npoints = point_tot + 2; % all vertices, the start and the finish
assert(isequal([Npoints Npoints],size(cgraph)));
assert(isequal(Npoints,length(hvec)));

% Check variable values
% The start and finish are the last two points, 100 apart
assert(abs(cgraph(end-1,end)-100)<1e-6);
assert(abs(hvec(end-1)-100)<1e-6);
assert(abs(hvec(end))<1e-6);

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));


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

%% TEST case: zero gap between polytopes
fig_num = 20001;
titleString = sprintf('TEST case: zero gap between polytopes');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;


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

close all;
fprintf(1,'Figure: 8XXXXXX: FAST mode cases\n');

%% Basic example - NO FIGURE
fig_num = 80001;
fprintf(1,'Figure: %.0f: FAST mode, empty fig_num\n',fig_num);
figure(fig_num); close(fig_num);

%% Compare speeds of pre-calculation versus post-calculation versus a fast variant
fig_num = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',fig_num);
figure(fig_num);
close(fig_num);

% map_name = "HST 1 100 SQT 0 1 0 1 SMV 0.01 0.001 1e-6 1111";
% plot_flag = 1; 
% disp_name = 0; 
% 
% line_style = 'r-';
% line_width = 2;
% 
% Niterations = 10;
% 
% % Do calculation without pre-calculation
% tic;
% for ith_test = 1:Niterations
%     % Call the function
%     [polytopes, h_fig] = fcn_MapGen_generatePolysFromName(map_name, plot_flag, disp_name, ([]), (line_style), (line_width));
% end
% slow_method = toc;
% 
% % Do calculation with pre-calculation, FAST_MODE on
% tic;
% for ith_test = 1:Niterations
%     % Call the function
%     [polytopes, h_fig] = fcn_MapGen_generatePolysFromName(map_name, plot_flag, disp_name, (-1), (line_style), (line_width));
% end
% fast_method = toc;
% 
% % Make sure plot did NOT open up
% figHandles = get(groot, 'Children');
% assert(~any(figHandles==fig_num));
% 
% % Plot results as bar chart
% figure(373737);
% clf;
% hold on;
% 
% X = categorical({'Normal mode','Fast mode'});
% X = reordercats(X,{'Normal mode','Fast mode'}); % Forces bars to appear in this exact order, not alphabetized
% Y = [slow_method fast_method ]*1000/Niterations;
% bar(X,Y)
% ylabel('Execution time (Milliseconds)')
% 
% 
% % Make sure plot did NOT open up
% figHandles = get(groot, 'Children');
% assert(~any(figHandles==fig_num));

%% TEST case: the figure number by name and by position, and wrong inputs
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: the figure number by name and by position, and wrong inputs\n',fig_num);

inputs = {[3 4 1 1 1], [0 0 2 -1 0], [6 8 3 -1 0], 'xy spatial only'};
answers = cell(3,2);
[answers{1,:}] = fcn_BoundedAStar_generateCostGraph(inputs{:},-1);
[answers{2,:}] = fcn_BoundedAStar_generateCostGraph(inputs{:},FigNum=-1);
close all;
[answers{3,:}] = fcn_BoundedAStar_generateCostGraph(inputs{:},FigNum=fig_num);
assert(max(abs(answers{1,1}-[0 5 5; 5 0 10; 5 10 0]),[],'all')<1e-9);
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% Each call must be refused with its own message
badCalls = {
    [inputs {fig_num, 'FigNum', fig_num}],    'BoundedAStar:generateCostGraph:optionGivenTwice'
    [inputs(1:3) {'no such mode'}],           'BoundedAStar:generateCostGraph:mode'};
for ith_bad = 1:size(badCalls,1)
    foundName = 'no error';
    try
        fcn_BoundedAStar_generateCostGraph(badCalls{ith_bad,1}{:});
    catch ME
        foundName = ME.identifier;
    end
    assert(strcmp(foundName,badCalls{ith_bad,2}));
end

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

% close all;

%% BUG case: points with a time, 4 columns (B004)
fig_num = 90004;
fprintf(1,'Figure: %.0f: BUG case, points with 4 columns (x,y,t,id)\n',fig_num);

all_pts = [3 4 0 1];
start   = [0 0 0 2];
finish  = [0 0 12 3];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xyz or xyt');

% Distances: point 1 to start is 5 (3-4-5), start to finish is 12, and point 1
% to finish is 13 (5-12-13)
assert(max(abs(cgraph - [0 5 13; 5 0 12; 13 12 0]),[],'all')<1e-9);
assert(max(abs(hvec - [13 12 0]))<1e-9);

% Points of different widths, or with NaN, are still refused
badCalls = {[0 0], finish, all_pts; start, [0 0 1], all_pts; start, finish, [3 4 NaN 1]};
for ith_bad = 1:size(badCalls,1)
    flagWasRefused = false;
    try
        fcn_BoundedAStar_generateCostGraph(badCalls{ith_bad,3}, badCalls{ith_bad,1}, badCalls{ith_bad,2}, 'xyz or xyt');
    catch ME
        flagWasRefused = startsWith(ME.identifier,'BoundedAStar:generateCostGraph:');
    end
    assert(flagWasRefused);
end

%% BUG case: a figure number gives a plot, not an error (B020)
fig_num = 90020;
fprintf(1,'Figure: %.0f: BUG case, with a figure number\n',fig_num);

all_pts = [3 4 1 1 1];
start   = [0 0 2 -1 0];
finish  = [6 8 3 -1 0];
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(all_pts, start, finish, 'xy spatial only', fig_num);

% Both legs through point 1 are 5 long (3-4-5)
assert(max(abs(cgraph - [0 5 5; 5 0 10; 5 10 0]),[],'all')<1e-9);
assert(max(abs(hvec - [5 10 0]))<1e-9);

% The figure holds something
figHandle = findall(groot,'Type','figure','Number',fig_num);
assert(~isempty(findall(figHandle,'Type','scatter')));

%% BUG case: this repo's switch turns the input checks off (B023)
fig_num = 90023;
fprintf(1,'Figure: %.0f: BUG case, the switch for input checks\n',fig_num);

% A point without a number is refused when the checks are on, and passes when
% they are off. The function listened to MapGen's switch before
oldCheck = getenv('MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS');
oldDebug = getenv('MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG');
setenv('MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG','0');
flagsWereRefused = [false false];
for ith_setting = 1:2
    setenv('MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS',num2str(ith_setting-1)); % 0, then 1
    try
        cgraph = fcn_BoundedAStar_generateCostGraph([3 NaN 1 1 1], [0 0 2 -1 0], [6 8 3 -1 0], 'xy spatial only');
    catch ME
        flagsWereRefused(ith_setting) = strcmp(ME.identifier,'BoundedAStar:generateCostGraph:allPts');
    end
end
setenv('MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS',oldCheck); % put the switches back
setenv('MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG',oldDebug);
assert(isequal(flagsWereRefused,[false true]));
assert(isnan(cgraph(1,2)));

%% Fail conditions
if 1==0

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
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§