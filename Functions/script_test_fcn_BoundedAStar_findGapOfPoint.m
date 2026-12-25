% script_test_fcn_BoundedAStar_findGapOfPoint
% tests fcn_BoundedAStar_findGapOfPoint

% Revision history
% 2025_08_25 - K. Hayes, kxh1031@psu.edu
% -- first write of script
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Corrected the header, which named another script
% - Each TEST case now sets the vertices itself; cases run separately
% - Replaced the FAST mode cases, which tested the Laps library, with cases
%   % that test this function
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from script_test_fcn_BoundedAStar_polytopePointGapLocation,
%   % so that the name starts with a verb, as the IVSG template asks
% - Added a TEST case: the old name still works and gives the same answer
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

%% DEMO case: calculate the 'gap' at a crossing point
fig_num = 10001;
titleString = sprintf('DEMO case: calculate the "gap" at a crossing point');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% BASIC example
vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
cross1 = [-2 0];
gap1 = fcn_BoundedAStar_findGapOfPoint(cross1,vertices,(fig_num))

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(gap1));

% Check variable values
assert(isequal(gap1, 4));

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

%% TEST case: Different crossing point
fig_num = 20001;
titleString = sprintf('TEST case: Entry and exit are on the same edge of the polytope');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
cross2 = [2 0];
gap2 = fcn_BoundedAStar_findGapOfPoint(cross2,vertices,fig_num)

sgtitle(titleString, 'Interpreter','none');

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(gap2));

% Check variable values
assert(isequal(gap2, 8));

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));

%% TEST case: Different crossing point
fig_num = 20002;
titleString = sprintf('TEST case: Entry and exit are on the same edge of the polytope');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
cross3 = [-2 0.75];
gap3 = fcn_BoundedAStar_findGapOfPoint(cross3,vertices,fig_num)

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(gap3));

% Check variable values
assert(isequal(gap3, 4));

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));

%% TEST case: Different crossing point
fig_num = 20003;
titleString = sprintf('TEST case: Entry and exit are on the same edge of the polytope');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
cross4 = [2 1];
gap4 = fcn_BoundedAStar_findGapOfPoint(cross4,vertices,fig_num)

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(gap4));

% Check variable values
assert(isequal(gap4, 1));

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));

%% TEST case: the old name still works, and warns
fig_num = 20091;
fprintf(1,'Figure %.0f: TEST case: the old name still works, and warns\n',fig_num);

vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
inputs = {[-2 0],vertices};
newAnswers = cell(1,1); oldAnswers = newAnswers;
[newAnswers{:}] = fcn_BoundedAStar_findGapOfPoint(inputs{:});

clear fcn_BoundedAStar_polytopePointGapLocation % it warns only at its first use
lastwarn('');
[oldAnswers{:}] = fcn_BoundedAStar_polytopePointGapLocation(inputs{:});
[~,warningName] = lastwarn;

assert(isequaln(newAnswers,oldAnswers));
assert(strcmp(warningName,'BoundedAStar:renamedFunction'));

%% TEST case: options by name and by position give the same answer
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: options by name and by position give the same answer\n',fig_num);

vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
inputs = {[-2 0],vertices};

answers = cell(3,1);
[answers{1,:}] = fcn_BoundedAStar_findGapOfPoint(inputs{:},-1);
[answers{2,:}] = fcn_BoundedAStar_findGapOfPoint(inputs{:},FigNum=-1);
[answers{3,:}] = fcn_BoundedAStar_findGapOfPoint(inputs{:},FigNum=[]);
assert(~isempty(answers{1,1}));
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));

% A figure number given by name opens that figure, as by position
close all;
fcn_BoundedAStar_findGapOfPoint(inputs{:},FigNum=fig_num);
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% The same option in both forms at once is refused
flagWasRefused = false;
try
    fcn_BoundedAStar_findGapOfPoint(inputs{:},fig_num,FigNum=fig_num);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:findGapOfPoint:optionGivenTwice');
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

% An 8-sided polytope, and a point on its left side
vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
cross1 = [-2 0];

gap1 = fcn_BoundedAStar_findGapOfPoint(cross1,vertices,([]));

% Check variable values
assert(isequal(gap1, 4));

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));


%% Basic fast mode - NO FIGURE, FAST MODE
fig_num = 80002;
fprintf(1,'Figure: %.0f: FAST mode, fig_num=-1\n',fig_num);
figure(fig_num); close(fig_num);

% An 8-sided polytope, and a point on its left side
vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
cross1 = [-2 0];

gap1 = fcn_BoundedAStar_findGapOfPoint(cross1,vertices,(-1));

% Check variable values
assert(isequal(gap1, 4));

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));


%% Compare speeds of normal mode versus fast mode
fig_num = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',fig_num);
figure(fig_num);
close(fig_num);

% An 8-sided polytope, and a point on its left side
vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
cross1 = [-2 0];

Niterations = 50;

% Do calculation in normal mode
tic;
for ith_test = 1:Niterations
    gap1 = fcn_BoundedAStar_findGapOfPoint(cross1,vertices,([]));
end
slow_method = toc;

% Do calculation with FAST_MODE on
tic;
for ith_test = 1:Niterations
    gap1 = fcn_BoundedAStar_findGapOfPoint(cross1,vertices,(-1));
end
fast_method = toc;

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));

% Plot results as bar chart
figure(373737);
clf;
hold on;

X = categorical({'Normal mode','Fast mode'});
X = reordercats(X,{'Normal mode','Fast mode'}); % Forces bars to appear in this exact order, not alphabetized
Y = [slow_method fast_method ]*1000/Niterations;
bar(X,Y)
ylabel('Execution time (Milliseconds)')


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






