% script_test_fcn_BoundedAStar_calculateBoundingEllipsePolytope
% tests fcn_BoundedAStar_calculateBoundingEllipsePolytope

% Revision history
% 2025_09_04 - K. Hayes, kxh1031@psu.edu
% -- initial write of script
% 2025_11_02 - S. Brennan
% -- changed fcn_BoundedAStar_polytopesGenerateAllPtsTable 
%    % to fcn_Visibility_polytopesGenerateAllPtsTable
%    % WARNING: inputs/outputs to this changed slightly. Function needs to 
%    % be rechecked
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In DEMO case 10001
%   % * The points table now leaves out the start and finish rows. Their
%   %   % obstacle ID of -1 cannot be used as an index (bug B001)
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Removed commented-out tests that were left from the Laps library
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added a TEST case: options by name and by position give the same answer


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

%% DEMO case: find bounding box 
fig_num = 10001;
titleString = sprintf('DEMO case: find bounding box');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

 % Generate polytope field
 polytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1, 100], [0 0 100 100],[],47474);
 trim_polytopes = fcn_MapGen_polytopesDeleteByAABB( polytopes, [0 0 100 100], (57575));
 shrunk_polytopes = fcn_MapGen_polytopesShrinkEvenly(trim_polytopes, 2.5, (-1));

 % Create all_pts
 xv = [shrunk_polytopes.xv];
 yv = [shrunk_polytopes.yv];
 point_tot = length(xv);
 start = [0 50 point_tot+1 0 0];
 finish = [100 50 point_tot+2 -1 0];

 % The table holds the obstacle points only. The start and finish have
 % obstacle ID -1, so they are left out.
 all_pts = fcn_VGraph_polytopesGenerateAllPtsTable(shrunk_polytopes, start(1:2), finish(1:2), -1);
 all_pts = all_pts(all_pts(:,4)>0,:);


 % Create bounded region
 bound_pts = all_pts;
 offsetperp=[15 15];
 offsetpara = [2 2];
 [bound_polytopes,bound_box,bound_pts,all_bound]= fcn_BoundedAStar_calculateBoundingEllipsePolytope(start,finish,shrunk_polytopes,all_pts,bound_pts,offsetperp,offsetpara,fig_num);

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isstruct(bound_polytopes));

% Check variable sizes
Npoly = 37;
assert(isequal(Npoly,length(bound_polytopes))); 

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

%% TEST case: This one returns nothing since there is no portion of the path in criteria
fig_num = 20001;
titleString = sprintf('TEST case: This one returns nothing since there is no portion of the path in criteria');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;



%% TEST case: options by name and by position give the same answer
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: options by name and by position give the same answer\n',fig_num);

clear box
box.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
box = fcn_MapGen_polytopesFillFieldsFromVertices(box);
[all_pts, start, finish] = fcn_VGraph_polytopesGenerateAllPtsTable(box, [0 50], [100 50], -1);
all_pts = all_pts(all_pts(:,4)>0,:); % leave out the start and finish
inputs = {start,finish,box,all_pts,all_pts,[15 15],[2 2]};

answers = cell(3,4);
[answers{1,:}] = fcn_BoundedAStar_calculateBoundingEllipsePolytope(inputs{:},-1);
[answers{2,:}] = fcn_BoundedAStar_calculateBoundingEllipsePolytope(inputs{:},FigNum=-1);
[answers{3,:}] = fcn_BoundedAStar_calculateBoundingEllipsePolytope(inputs{:},FigNum=[]);
assert(~isempty(answers{1,1}));
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));

% A figure number given by name opens that figure, as by position
close all;
fcn_BoundedAStar_calculateBoundingEllipsePolytope(inputs{:},FigNum=fig_num);
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% The same option in both forms at once is refused
flagWasRefused = false;
try
    fcn_BoundedAStar_calculateBoundingEllipsePolytope(inputs{:},fig_num,FigNum=fig_num);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:calculateBoundingEllipsePolytope:optionGivenTwice');
end
assert(flagWasRefused);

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

% (no case yet)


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

%% BUG 

%% Fail conditions
if 1==0
    %
        % (none yet)
        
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
