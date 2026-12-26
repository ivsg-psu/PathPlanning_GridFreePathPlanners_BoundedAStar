% script_test_fcn_BoundedAStar_demoIcon.m
% tests fcn_BoundedAStar_demoIcon.m
%
% IVSG template: test script v1.2 (2026-12-12)

% REVISION HISTORY:
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - first write of the code (Templates W034)
%
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Copied from Templates (release v1.10) and renamed for this repo
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Copied into BoundedAStar from the PlannerTools library, which had it from
%   % the IVSG template v1.10. Only the names changed

% TO-DO:
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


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
%
% Each DEMO case is written to be copied: the call is on its own line,
% exactly as a person would type it, with a comment explaining each input.
% Anything only the test needs is marked "For automatic testing only".
% Checks that need captured output (evalc) or hidden setup go in the TEST
% cases below, never here.

close all;
fprintf(1,'Figure: 1XXXXXX: DEMO cases\n');

%% DEMO case: The play icon, 28 pixels, shown large
figNum = 10001;
titleString = sprintf('DEMO case: The play icon, 28 pixels, shown large');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% The call, exactly as you would type it:
%   'play'     - which icon
%   SizePixels - its width and height in pixels
%   FigNum     - a figure to show it in, large
iconImage = fcn_BoundedAStar_demoIcon('play', SizePixels=28, FigNum=figNum);

% For automatic testing only: check the results
assert(isequal(size(iconImage), [28 28 3]));
assert(all(iconImage(:) >= 0 & iconImage(:) <= 1));

% Make sure plot opened up
assert(isequal(get(gcf,'Number'),figNum));


%% Check assertions for basic path operations and function testing
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%                              _   _
%      /\                     | | (_)
%     /  \   ___ ___  ___ _ __| |_ _  ___  _ __  ___
%    / /\ \ / __/ __|/ _ \ '__| __| |/ _ \| '_ \/ __|
%   / ____ \\__ \__ \  __/ |  | |_| | (_) | | | \__ \
%  /_/    \_\___/___/\___|_|   \__|_|\___/|_| |_|___/
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Assertions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 2

close all;
fprintf(1,'Figure: 2XXXXXX: TEST cases\n');

%% TEST case: Every icon is drawn, in its colour, on its background
figNum = 20001;
titleString = sprintf('TEST case: Every icon is drawn, in its colour, on its background');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

iconNames = {'play','pause','stepBack','stepForward','panelBack','panelForward', ...
    'minus','plus','close','startOver','check','run'};
backgroundColor = [0.9 0.9 0.9];
iconColor = [0.1 0.3 0.6];
for ith_icon = 1:numel(iconNames)
    iconImage = fcn_BoundedAStar_demoIcon(iconNames{ith_icon}, SizePixels=24, Color=iconColor, BackgroundColor=backgroundColor);
    assert(isequal(size(iconImage), [24 24 3]));
    % The corner pixel is background; some pixel is fully the icon's colour
    assert(isequal(squeeze(iconImage(1,1,:))', backgroundColor), '%s: corner is not background', iconNames{ith_icon});
    pixelList = reshape(iconImage, [], 3);
    assert(any(all(abs(pixelList - iconColor) < 1E-9, 2)), '%s: no pixel is fully the icon colour', iconNames{ith_icon});
end
% 'blank' is the background only
iconImage = fcn_BoundedAStar_demoIcon('blank', SizePixels=10, BackgroundColor=backgroundColor);
assert(all(abs(reshape(iconImage,[],3) - backgroundColor) < 1E-12, 'all'));

%% TEST case: Step icons are plainly smaller than panel icons
figNum = 20002;
titleString = sprintf('TEST case: Step icons are plainly smaller than panel icons');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Covered area = how far the pixels are from the background, summed
coveredArea = @(name) sum(sum(1 - mean(fcn_BoundedAStar_demoIcon(name, SizePixels=40, Color=[0 0 0], BackgroundColor=[1 1 1]), 3)));
assert(coveredArea('panelForward') >= 2*coveredArea('stepForward'));
assert(coveredArea('panelBack') >= 2*coveredArea('stepBack'));
% The pause bars are thin: each covers less than a sixth of the width
pauseImage = mean(fcn_BoundedAStar_demoIcon('pause', SizePixels=60, Color=[0 0 0], BackgroundColor=[1 1 1]), 3);
middleRow = pauseImage(30,:) < 0.5;
barRuns = diff([0 middleRow 0]);
barWidths = find(barRuns==-1) - find(barRuns==1);
assert(2==numel(barWidths) && all(barWidths < 60/6));

%% TEST case: Wrong inputs are errors
figNum = 20003;
titleString = sprintf('TEST case: Wrong inputs are errors');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

badCases = {
    {'rewind'},                      'BoundedAStar:demoIcon:badName';
    {3},                             'BoundedAStar:demoIcon:badName';
    {'play', 'SizePixels', 2},       'BoundedAStar:demoIcon:badOption';
    {'play', 'Color', [2 0 0]},      'BoundedAStar:demoIcon:badOption';
    {'play', 'BackgroundColor', 1},  'BoundedAStar:demoIcon:badOption'};
for ith_case = 1:size(badCases,1)
    flag_errored = false;
    try
        fcn_BoundedAStar_demoIcon(badCases{ith_case,1}{:});
    catch ME
        flag_errored = true;
        assert(strcmp(ME.identifier, badCases{ith_case,2}));
    end
    assert(flag_errored);
end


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
figNum = 80001;
fprintf(1,'Figure: %.0f: FAST mode, empty figNum\n',figNum);

iconImage = fcn_BoundedAStar_demoIcon('close', SizePixels=22, FigNum=[]);
assert(isequal(size(iconImage), [22 22 3]));
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% Basic fast mode - NO FIGURE, FAST MODE
figNum = 80002;
fprintf(1,'Figure: %.0f: FAST mode, figNum=-1\n',figNum);

iconImage = fcn_BoundedAStar_demoIcon('close', SizePixels=22, FigNum=-1);
assert(isequal(size(iconImage), [22 22 3]));
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% Compare speeds of normal mode and fast mode
figNum = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',figNum);

Niterations = 20;

normalTimer = tic;
for ith_test = 1:Niterations
    fcn_BoundedAStar_demoIcon('startOver', SizePixels=24, FigNum=[]);
end
slow_method = toc(normalTimer);

fastTimer = tic;
for ith_test = 1:Niterations
    fcn_BoundedAStar_demoIcon('startOver', SizePixels=24, FigNum=-1);
end
fast_method = toc(fastTimer);

% Plot results as bar chart
speedFigure = figure(373737);
clf(speedFigure);
speedAxes = axes(speedFigure);
hold(speedAxes, 'on');
barLabels = {'Normal mode','Fast mode (FigNum=-1)'};
X = categorical(barLabels);
X = reordercats(X,barLabels); % Forces bars to appear in this exact order, not alphabetized
Y = [slow_method fast_method]*1000/Niterations;
bar(speedAxes, X, Y)
ylabel(speedAxes, 'Execution time (Milliseconds)')
fprintf(1,'Average time per call (ms): normal %.3f, fast mode %.3f\n',Y(1),Y(2));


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
% (none yet)

%% Fail conditions
if 1==0

    %% Fails because there is no icon of that name
    fcn_BoundedAStar_demoIcon('rewind');

    %% Fails because an icon needs at least 4 pixels
    fcn_BoundedAStar_demoIcon('play', SizePixels=2);

end


%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/ \__,_|\___|
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% (none)
