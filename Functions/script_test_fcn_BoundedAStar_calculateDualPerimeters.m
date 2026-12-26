% script_test_fcn_BoundedAStar_calculateDualPerimeters
% tests fcn_BoundedAStar_calculateDualPerimeters

% Revision history
% 2025_08_25 - K. Hayes, kxh1031@psu.edu
% -- first write of script
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Replaced the FAST mode cases, which tested the Laps library, with cases
%   % that test this function
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Renamed from script_test_fcn_BoundedAStar_polytopeCalculateDualPerimeters,
%   % so that the name starts with a verb, as the IVSG template asks
% - Added a TEST case: the old name still works and gives the same answer
% - Added a TEST case: options by name and by position give the same answer
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added BUG case 90026 (vertices that are not closed, bug B026)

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

%% DEMO case: calculate the polytope perimeters in each direction
fig_num = 10001;
titleString = sprintf('DEMO case: calculate the polytope perimeters in each direction');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Generate example polytope
polytope.xv=[2 1 -1 -2 -2 -1 1 2];
polytope.yv=[1 2 2 1 -1 -2 -2 -1];
xv = polytope.xv;
yv = polytope.yv;
polytope.vertices=[[polytope.xv polytope.xv(1)]' [polytope.yv polytope.yv(1)]'];
polytope.distances = sum((polytope.vertices(1:end-1,:) - polytope.vertices(2:end,:)).^2,2).^0.5;
[centroid,polytope.area] = fcn_MapGen_polytopeCentroidAndArea([[xv xv(1)]',[yv yv(1)]']);     
Cx = centroid(1,1);
Cy = centroid(1,2);
polytope.mean = [Cx, Cy];
polytope.cost = 0.3;

% Specify entry and exit points
xing1 = [-2 0];
xing2 = [2 1];

% Calculate perimeter in both directions from entry to exit
[perimeter1,perimeter2]=fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2,fig_num)

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(perimeter1));
assert(isnumeric(perimeter2));

% Check variable sizes
assert(isequal(1,length(perimeter1))); 
assert(isequal(1,length(perimeter2)));

% Check variable values
assert(isequal(round(perimeter1,4), 7.8284));
assert(isequal(round(perimeter2,4), 5.8284));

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

%% TEST case: Entry and exit are on the same edge of the polytope
fig_num = 20001;
titleString = sprintf('TEST case: Entry and exit are on the same edge of the polytope');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Generate example polytope
polytope.xv=[2 1 -1 -2 -2 -1 1 2];
polytope.yv=[1 2 2 1 -1 -2 -2 -1];
xv = polytope.xv;
yv = polytope.yv;
polytope.vertices=[[polytope.xv polytope.xv(1)]' [polytope.yv polytope.yv(1)]'];
polytope.distances = sum((polytope.vertices(1:end-1,:) - polytope.vertices(2:end,:)).^2,2).^0.5;
[centroid,polytope.area] = fcn_MapGen_polytopeCentroidAndArea([[xv xv(1)]',[yv yv(1)]']);     
Cx = centroid(1,1);
Cy = centroid(1,2);
polytope.mean = [Cx, Cy];
polytope.cost = 0.3;

% Specify entry and exit points
xing1 = [-2 0.75];
xing2 = [-2 -0.75];

% Calculate perimeter in both directions from entry to exit
[perimeter1,perimeter2]=fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2, fig_num)

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(perimeter1));
assert(isnumeric(perimeter2));

% Check variable sizes
assert(isequal(1,length(perimeter1))); 
assert(isequal(1,length(perimeter2)));

% Check variable values
assert(isequal(round(perimeter1,4), 1.5000));
assert(isequal(round(perimeter2,4), 12.1569));

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));


%% TEST case: Entry and exit perfectly split the polytope at y = 0
fig_num = 20002;
titleString = sprintf('TEST case: Entry and exit perfectly split the polytope at y = 0');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Generate example polytope
polytope.xv=[2 1 -1 -2 -2 -1 1 2];
polytope.yv=[1 2 2 1 -1 -2 -2 -1];
xv = polytope.xv;
yv = polytope.yv;
polytope.vertices=[[polytope.xv polytope.xv(1)]' [polytope.yv polytope.yv(1)]'];
polytope.distances = sum((polytope.vertices(1:end-1,:) - polytope.vertices(2:end,:)).^2,2).^0.5;
[centroid,polytope.area] = fcn_MapGen_polytopeCentroidAndArea([[xv xv(1)]',[yv yv(1)]']);     
Cx = centroid(1,1);
Cy = centroid(1,2);
polytope.mean = [Cx, Cy];
polytope.cost = 0.3;

% Specify entry and exit points
xing1 = [-2 0];
xing2 = [2 0];

% Calculate perimeter in both directions from entry to exit
[perimeter1,perimeter2]=fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2,fig_num)

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(perimeter1));
assert(isnumeric(perimeter2));

% Check variable sizes
assert(isequal(1,length(perimeter1))); 
assert(isequal(1,length(perimeter2)));

% Check variable values
assert(isequal(round(perimeter1,4), 6.8284));
assert(isequal(round(perimeter2,4), 6.8284));

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));


%% TEST case: Entry and exit are the same point
fig_num = 20003;
titleString = sprintf('TEST case: Entry and exit are the same point');
fprintf(1,'Figure %.0f: %s\n',fig_num, titleString);
figure(fig_num); clf;

% Generate example polytope
polytope.xv=[2 1 -1 -2 -2 -1 1 2];
polytope.yv=[1 2 2 1 -1 -2 -2 -1];
xv = polytope.xv;
yv = polytope.yv;
polytope.vertices=[[polytope.xv polytope.xv(1)]' [polytope.yv polytope.yv(1)]'];
polytope.distances = sum((polytope.vertices(1:end-1,:) - polytope.vertices(2:end,:)).^2,2).^0.5;
[centroid,polytope.area] = fcn_MapGen_polytopeCentroidAndArea([[xv xv(1)]',[yv yv(1)]']);     
Cx = centroid(1,1);
Cy = centroid(1,2);
polytope.mean = [Cx, Cy];
polytope.cost = 0.3;

% Specify entry and exit points
xing1 = [-2 0];
xing2 = [-2 0];

% Calculate perimeter in both directions from entry to exit
[perimeter1,perimeter2]=fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2,fig_num)

sgtitle(titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(perimeter1));
assert(isnumeric(perimeter2));

% Check variable sizes
assert(isequal(1,length(perimeter1))); 
assert(isequal(1,length(perimeter2)));

% Check variable values
assert(isequal(round(perimeter1,4), 13.6569));
assert(isequal(round(perimeter2,4), 0.0000));

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),fig_num));


%% TEST case: the old name still works, and warns
fig_num = 20091;
fprintf(1,'Figure %.0f: TEST case: the old name still works, and warns\n',fig_num);

clear polytope
polytope.vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
polytope = fcn_MapGen_polytopesFillFieldsFromVertices(polytope);
inputs = {polytope,[-2 0],[2 1]};
newAnswers = cell(1,2); oldAnswers = newAnswers;
[newAnswers{:}] = fcn_BoundedAStar_calculateDualPerimeters(inputs{:});

clear fcn_BoundedAStar_polytopeCalculateDualPerimeters % it warns only at its first use
lastwarn('');
[oldAnswers{:}] = fcn_BoundedAStar_polytopeCalculateDualPerimeters(inputs{:});
[~,warningName] = lastwarn;

assert(isequaln(newAnswers,oldAnswers));
assert(strcmp(warningName,'BoundedAStar:renamedFunction'));

%% TEST case: options by name and by position give the same answer
fig_num = 20092;
fprintf(1,'Figure %.0f: TEST case: options by name and by position give the same answer\n',fig_num);

clear polytope
polytope.vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
polytope = fcn_MapGen_polytopesFillFieldsFromVertices(polytope);
inputs = {polytope,[-2 0],[2 1]};

answers = cell(3,2);
[answers{1,:}] = fcn_BoundedAStar_calculateDualPerimeters(inputs{:},-1);
[answers{2,:}] = fcn_BoundedAStar_calculateDualPerimeters(inputs{:},FigNum=-1);
[answers{3,:}] = fcn_BoundedAStar_calculateDualPerimeters(inputs{:},FigNum=[]);
assert(~isempty(answers{1,1}));
assert(isequaln(answers(1,:),answers(2,:)));
assert(isequaln(answers(1,:),answers(3,:)));

% A figure number given by name opens that figure, as by position
close all;
fcn_BoundedAStar_calculateDualPerimeters(inputs{:},FigNum=fig_num);
assert(~isempty(findall(groot,'Type','figure','Number',fig_num)));

% The same option in both forms at once is refused
flagWasRefused = false;
try
    fcn_BoundedAStar_calculateDualPerimeters(inputs{:},fig_num,FigNum=fig_num);
catch ME
    flagWasRefused = strcmp(ME.identifier,'BoundedAStar:calculateDualPerimeters:optionGivenTwice');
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

% An 8-sided polytope, with a path that enters at (-2,0) and leaves at (2,1)
clear polytope
polytope.vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
polytope = fcn_MapGen_polytopesFillFieldsFromVertices(polytope);
xing1 = [-2 0];
xing2 = [2 1];

[perimeter1,perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2,([]));

% Check variable values
assert(isequal(round(perimeter1,4), 7.8284));
assert(isequal(round(perimeter2,4), 5.8284));

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));


%% Basic fast mode - NO FIGURE, FAST MODE
fig_num = 80002;
fprintf(1,'Figure: %.0f: FAST mode, fig_num=-1\n',fig_num);
figure(fig_num); close(fig_num);

% An 8-sided polytope, with a path that enters at (-2,0) and leaves at (2,1)
clear polytope
polytope.vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
polytope = fcn_MapGen_polytopesFillFieldsFromVertices(polytope);
xing1 = [-2 0];
xing2 = [2 1];

[perimeter1,perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2,(-1));

% Check variable values
assert(isequal(round(perimeter1,4), 7.8284));
assert(isequal(round(perimeter2,4), 5.8284));

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==fig_num));


%% Compare speeds of normal mode versus fast mode
fig_num = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',fig_num);
figure(fig_num);
close(fig_num);

% An 8-sided polytope, with a path that enters at (-2,0) and leaves at (2,1)
clear polytope
polytope.vertices = [2 1; 1 2; -1 2; -2 1; -2 -1; -1 -2; 1 -2; 2 -1; 2 1];
polytope = fcn_MapGen_polytopesFillFieldsFromVertices(polytope);
xing1 = [-2 0];
xing2 = [2 1];

Niterations = 50;

% Do calculation in normal mode
tic;
for ith_test = 1:Niterations
    [perimeter1,perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2,([]));
end
slow_method = toc;

% Do calculation with FAST_MODE on
tic;
for ith_test = 1:Niterations
    [perimeter1,perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(polytope,xing1,xing2,(-1));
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

%% BUG case: vertices that do not repeat the first corner (B026)
fig_num = 90026;
fprintf(1,'Figure: %.0f: BUG case, vertices that do not repeat the first corner\n',fig_num);

% A box, 20 wide and 25 high, entered on its left side and left on its right
% side at y = 50: 5+20+5 along the bottom, 20+20+20 along the top
clear closedBox
closedBox.vertices = [40 45; 60 45; 60 70; 40 70; 40 45];
closedBox.distances = [20; 25; 20; 25];
openBox = closedBox;
openBox.vertices = closedBox.vertices(1:4,:);
expected = [30 60];

[perimeter1, perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(closedBox,[40 50],[60 50]);
assert(max(abs(sort([perimeter1 perimeter2])-expected))<1e-9);
[perimeter1, perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(openBox,[40 50],[60 50]);
assert(max(abs(sort([perimeter1 perimeter2])-expected))<1e-9);

% The same with the sides as a row, as this function's help describes them
openBox.distances = openBox.distances';
[perimeter1, perimeter2] = fcn_BoundedAStar_calculateDualPerimeters(openBox,[40 50],[60 50]);
assert(max(abs(sort([perimeter1 perimeter2])-expected))<1e-9);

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