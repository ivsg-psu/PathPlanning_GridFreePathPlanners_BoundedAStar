% script_test_fcn_BoundedAStar_demoPanels.m
% tests fcn_BoundedAStar_demoPanels.m
%
% IVSG template: test script v1.2 (2026-12-12)

% REVISION HISTORY:
%
% 2026_12_14 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - first write of the code in VertexSkeleton, for its demoPanels function
%   % (VertexSkeleton W024, W025)
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - copied into Templates for fcn_BoundedAStar_demoPanels (Templates W034)
% - eight buttons now (Close added); TEST 20010: the Close button, and
%   % the q and Escape keys, close the figure (Templates Q031)
% - TEST 20001 checks Play / Pause is framed with a thick border and bold
%   % (Sean, T003)
% - the buttons show standard symbols, in Sean's order, with hover text;
%   % the speed shows between slower and faster (TEST 20001, 20003, 20008;
%   % Sean, T003)
% - TEST 20014: marks on the progress bar in a long animation, and a click
%   % near one lands on it (Templates W041)
%
% 2026_12_17 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% (The entries of 2026_12_17 to 2026_12_19 were made in PlotRoad's copy of
% this test, and brought back here on 2026_12_22.)
% - TEST 20015: a map-axes (geoaxes) tile is deleted before the next
%   % step, as an axes tile is (PlotRoad Q033 A)
% - TEST 20016: a panel tile ('demoPanels_panelTile') is kept between a
%   % panel's steps and deleted when the panel changes (PlotRoad bug
%   % B007, Q047 C)
%
% 2026_12_18 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - BUG case 90001: while the play loop runs, or a drawing is under way, a
%   % click only asks for a redraw; with neither, it draws at once (card
%   % #2, bugs B006 and B007, Sean's Q065 A)
%
% 2026_12_19 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - BUG case 90002: Play / Pause swaps two stacked buttons; no button's
%   % picture changes (bug B006, Sean's Q075 A)
% - TEST 20017: frames by the clock (a panel's FrameFcn) fill each step
%   % while playing, with growing fractions; none while paused or when a
%   % step's time is used up (PlotRoad T008, Sean's Q082 A)
%
% 2026_12_22 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - brought PlotRoad's cases above back into Templates (Templates W043)
% - TEST 20018: each step starts with a clean plot, and may have its own
%   % title; TEST 20019: a legend of 4 rows stays clear of the x label
%   % (VDClass W112; Templates W044)
% - TEST 20020 to 20022: the zoom controls, a panel's own controls, and
%   % the zoom kept through frames by the clock (Templates W045)
% - BUG case 90003: closing the figure while a step is being drawn is not
%   % an error; BUG case 90004: steps do not get slower as an animation
%   % goes on
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - BUG case 90004: counts the objects the steps leave behind, in place of
%   % only timing them, which could fail the case with nothing wrong
%   % (Templates B001, W050)
%
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - BUG case 90005: a color bar does not make the plot narrower at every
%   % step (PlotRoad's request W040; Templates W051)
% - TEST 20017: on a busy computer, or in a new MATLAB, plays again with
%   % longer steps before saying a step had too few frames (AStar's request
%   % W015, Greedy's request W007; Templates W054)
% - TEST 20018: uses a demo's own figure size, not this computer's default,
%   % which may be too short for the title check, and checks the title's
%   % room in shorter figures too (Dijkstra's request W008; Templates W055)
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

%% DEMO case: A square, then the square shrinking in 10 steps
figNum = 10001;
titleString = sprintf('DEMO case: A square, then the square shrinking in 10 steps');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% The panels: each has its narration (Lines), its number of steps
% (Nsteps), how long each step shows while playing (Seconds), and a
% function that draws it from scratch at any step (DrawFcn)
panels(1).Lines = {'A 1 x 1 square'};
panels(1).Nsteps = 1;
panels(1).Seconds = 1;
panels(1).DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawSquare(axesHandle, 0);
panels(2).Lines = {'The square shrinking: each wall moves in by 0.05 per step'};
panels(2).Nsteps = 10;
panels(2).Seconds = 0.2;
panels(2).DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawSquare(axesHandle, 0.05*stepIndex);

% The call, exactly as you would type it:
%   panels    - the panels, above
%   Goal      - the first line of the title
%   WaitAtEnd - false: return once it has played (true, the default,
%               keeps the figure for the reader to step through, until
%               they close it)
%   FigNum    - the figure to use
demoFigure = fcn_BoundedAStar_demoPanels(panels, Goal='Demo: a square', WaitAtEnd=false, FigNum=figNum);

% For automatic testing only: check the results. It played to the end of
% the last panel, and stopped.
state = getappdata(demoFigure, 'demoPanelsState');
assert(2==state.Panel && 10==state.Step && ~state.IsPlaying);
assert(contains(get(findobj(demoFigure,'Tag','demoPanels_label'),'String'), 'Panel 2 of 2, step 10 of 10'));

% Make sure plot opened up: this case's figure has axes and eight buttons
% shown (Play and Pause are two stacked buttons, one hidden; bug B006)
assert(~isempty(findobj(demoFigure,'Type','axes')));
assert(8==numel(findobj(demoFigure,'Style','pushbutton','Visible','on')));
assert(9==numel(findobj(demoFigure,'Style','pushbutton')));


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

%% TEST case: Opens paused at a chosen panel, with its title and label
figNum = 20001;
titleString = sprintf('TEST case: Opens paused at a chosen panel, with its title and label');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, Goal='Test goal', StartPanel=2, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);

state = getappdata(demoFigure, 'demoPanelsState');
assert(2==state.Panel && 1==state.Step && ~state.IsPlaying);

% The text at the top: the goal with the count (bold), then the panel's
% lines and the step's lines (text boxes, found with findall)
goalText = get(findall(demoFigure,'Tag','demoPanels_goal'),'String');
assert(strcmp(goalText, 'Test goal   [Panel 2 of 3, step 1 of 4]'));
narrationText = get(findall(demoFigure,'Tag','demoPanels_narration'),'String');
assert(isequal(narrationText, {'Panel two'; 'drawn: panel 2, step 1'}));
% The axes' own title is left empty
assert(isempty(get(get(findobj(demoFigure,'Type','axes'),'Title'),'String')));

% The label and the Play button say it is paused
assert(contains(get(findobj(demoFigure,'Tag','demoPanels_label'),'String'), 'Panel 2 of 3, step 1 of 4'));
assert(contains(get(findobj(demoFigure,'Tag','demoPanels_label'),'String'), '(paused)'));
% (paused: the Play button shows the play icon, and its hover text says
% "Play")
assert(strcmp(get(findobj(demoFigure,'Tag','demoPanels_play'),'UserData'), 'play'));
assert(startsWith(get(findobj(demoFigure,'Tag','demoPanels_play'),'TooltipString'), 'Play'));
assert(strcmp(get(findobj(demoFigure,'Tag','demoPanels_speed'),'String'), '1.0x'));
% Layout L3 (D027), checked by position: every control has hover words;
% the top row, left to right, is back one panel, back one step, Play,
% forward one step, forward one panel, centered under the plot, with the
% panel buttons set further apart than the step buttons; the speed row
% (slower, speed, faster) is under Play and centered on it; Close is at
% the bottom right; everything is in the strip, below the plot axes
allControls = {'demoPanels_previousPanel','demoPanels_previousStep','demoPanels_play', ...
    'demoPanels_nextStep','demoPanels_nextPanel','demoPanels_slower','demoPanels_speed', ...
    'demoPanels_faster','demoPanels_close'};
controlBox = struct();
for ith_control = 1:numel(allControls)
    thisControl = findobj(demoFigure,'Tag',allControls{ith_control});
    assert(~isempty(get(thisControl,'TooltipString')), '%s has no hover text', allControls{ith_control});
    controlBox.(allControls{ith_control}) = getpixelposition(thisControl, true); % [left bottom width height], in the figure
end
figurePixels = getpixelposition(demoFigure);
middleOf = @(box) box(1) + box(3)/2;
topRow = {'demoPanels_previousPanel','demoPanels_previousStep','demoPanels_play','demoPanels_nextStep','demoPanels_nextPanel'};
topRowLefts = cellfun(@(name) controlBox.(name)(1), topRow);
assert(issorted(topRowLefts, 'strictascend'), 'the top row is not in Sean''s order');
assert(abs(middleOf(controlBox.demoPanels_play) - figurePixels(3)/2) <= 2, 'Play is not centered under the plot');
stepGap = controlBox.demoPanels_play(1) - (controlBox.demoPanels_previousStep(1) + controlBox.demoPanels_previousStep(3));
panelGap = controlBox.demoPanels_previousStep(1) - (controlBox.demoPanels_previousPanel(1) + controlBox.demoPanels_previousPanel(3));
assert(panelGap > 2*stepGap, 'the panel buttons are not set apart from the trio');
speedRow = {'demoPanels_slower','demoPanels_speed','demoPanels_faster'};
assert(issorted(cellfun(@(name) controlBox.(name)(1), speedRow), 'strictascend'));
assert(all(cellfun(@(name) controlBox.(name)(2) + controlBox.(name)(4), speedRow) < controlBox.demoPanels_play(2)), 'the speed row is not under Play');
assert(abs(middleOf(controlBox.demoPanels_speed) - middleOf(controlBox.demoPanels_play)) <= 2, 'the speed is not centered under Play');
assert(controlBox.demoPanels_slower(3) < controlBox.demoPanels_previousStep(3), 'minus is not smaller than the other buttons');
assert(figurePixels(3) - (controlBox.demoPanels_close(1) + controlBox.demoPanels_close(3)) <= 20 && controlBox.demoPanels_close(2) <= 20, 'Close is not at the bottom right');
% Rows do not touch: the progress bar is at least 8 pixels above Play's
% frame, and the status line at least 6 pixels above the bar (Sean, T003:
% the bar sat on Play's frame)
progressBox = getpixelposition(findall(demoFigure,'Tag','demoPanels_progress'), true);
playFrameBox = getpixelposition(findall(demoFigure,'Tag','demoPanels_playFrame'), true);
statusBox = getpixelposition(findobj(demoFigure,'Tag','demoPanels_label'), true);
assert(progressBox(2) >= playFrameBox(2) + playFrameBox(4) + 8, 'the progress bar is too close to Play');
assert(statusBox(2) >= progressBox(2) + progressBox(4) + 6, 'the status line is too close to the progress bar');
mainAxesBox = getpixelposition(findobj(demoFigure,'Type','axes'), true);
stripBox = getpixelposition(findall(demoFigure,'Tag','demoPanels_strip'));
assert(mainAxesBox(2) > stripBox(2) + stripBox(4), 'the plot axes reach into the control strip');
% The step icons are plainly smaller than the panel icons (Sean, T003):
% fewer dark pixels in a button of the same size
countDark = @(name) sum(sum(mean(get(findobj(demoFigure,'Tag',name),'CData'),3) < 0.5));
assert(countDark('demoPanels_nextPanel') >= 2*countDark('demoPanels_nextStep'), 'step icons are not plainly smaller than panel icons');
assert(countDark('demoPanels_previousPanel') >= 2*countDark('demoPanels_previousStep'));
% Play / Pause is the main button: in a frame with a thick border
playButton = findobj(demoFigure,'Tag','demoPanels_play');
assert(strcmp(get(get(playButton,'Parent'),'Tag'), 'demoPanels_playFrame'));
assert(get(get(playButton,'Parent'),'BorderWidth') >= 3);

% Drawn once
assert(1==drawCounter('2'));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: The step and panel buttons move back and forward
figNum = 20002;
titleString = sprintf('TEST case: The step and panel buttons move back and forward');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);

% From panel 1 (one step): step forward goes to panel 2, step 1
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 1]));
% Three more steps: panel 2, step 4; one more: panel 3, step 1
for ith_press = 1:3
    fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
end
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 4]));
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(isequal(fcn_INTERNAL_where(demoFigure), [3 1]));
% Step back from panel 3, step 1: the LAST step of panel 2
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousStep');
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 4]));
% Panel back: panel 1, step 1; again: stays there
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousPanel');
assert(isequal(fcn_INTERNAL_where(demoFigure), [1 1]));
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousPanel');
assert(isequal(fcn_INTERNAL_where(demoFigure), [1 1]));
% Step back at the very start: stays there
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousStep');
assert(isequal(fcn_INTERNAL_where(demoFigure), [1 1]));
% Panel forward twice: panel 3; again: stays there
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(isequal(fcn_INTERNAL_where(demoFigure), [3 1]));
% Step forward to the last step, then once more: stays there
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(isequal(fcn_INTERNAL_where(demoFigure), [3 2]));

% Every move redraws from scratch: the axes hold only what the last draw
% made (one line)
assert(isscalar(findobj(findobj(demoFigure,'Type','axes'),'Type','line')));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: The keyboard does what the buttons do
figNum = 20003;
titleString = sprintf('TEST case: The keyboard does what the buttons do');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
keyFcn = get(demoFigure, 'WindowKeyPressFcn');

keyFcn(demoFigure, struct('Key','downarrow'));   % next panel
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 1]));
keyFcn(demoFigure, struct('Key','rightarrow'));  % next step
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 2]));
keyFcn(demoFigure, struct('Key','leftarrow'));   % previous step
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 1]));
keyFcn(demoFigure, struct('Key','pagedown'));    % next panel
assert(isequal(fcn_INTERNAL_where(demoFigure), [3 1]));
keyFcn(demoFigure, struct('Key','uparrow'));     % previous panel
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 1]));
keyFcn(demoFigure, struct('Key','x'));           % any other key: nothing
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 1]));
% Plus and minus change the speed (read from the typed character), not
% the place
keyFcn(demoFigure, struct('Key','equal','Character','+'));
state = getappdata(demoFigure, 'demoPanelsState');
assert(1.5==state.PlaySpeed && isequal(fcn_INTERNAL_where(demoFigure), [2 1]));
keyFcn(demoFigure, struct('Key','hyphen','Character','-'));
keyFcn(demoFigure, struct('Key','subtract','Character','-'));
state = getappdata(demoFigure, 'demoPanelsState');
assert(abs(state.PlaySpeed-2/3) < 1E-12);
% The space bar plays (the loop is not running here, so it only marks it)
keyFcn(demoFigure, struct('Key','space'));
state = getappdata(demoFigure, 'demoPanelsState');
assert(state.IsPlaying);
% (playing: the pause icon, and the hover text says "Pause")
assert(strcmp(get(findobj(demoFigure,'Tag','demoPanels_play'),'UserData'), 'pause'));
assert(startsWith(get(findobj(demoFigure,'Tag','demoPanels_play'),'TooltipString'), 'Pause'));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: Playing goes through every step once, then stops
figNum = 20004;
titleString = sprintf('TEST case: Playing goes through every step once, then stops');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, PlaySpeed=1000, WaitAtEnd=false, FigNum=figNum);

state = getappdata(demoFigure, 'demoPanelsState');
assert(3==state.Panel && 2==state.Step && ~state.IsPlaying);
% Each step drawn once: panel 1 once, panel 2 four times, panel 3 twice
assert(1==drawCounter('1') && 4==drawCounter('2') && 2==drawCounter('3'));
% Play from the very end starts again at the first panel
fcn_INTERNAL_press(demoFigure, 'demoPanels_play');
assert(isequal(fcn_INTERNAL_where(demoFigure), [1 1]));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: The figure is found by its Tag and reused
figNum = 20005;
titleString = sprintf('TEST case: The figure is found by its Tag and reused');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
firstFigure = fcn_BoundedAStar_demoPanels(panels, FigureTag='test_demoPanels_tag', AutoPlay=false, WaitAtEnd=false);
secondFigure = fcn_BoundedAStar_demoPanels(panels, FigureTag='test_demoPanels_tag', AutoPlay=false, WaitAtEnd=false);
assert(firstFigure==secondFigure);
assert(isscalar(findobj(groot,'Type','figure','Tag','test_demoPanels_tag')));
% Cleared before reuse: still nine buttons (eight shown, the other of
% Play / Pause hidden), not eighteen
assert(9==numel(findobj(secondFigure,'Style','pushbutton')));
close(secondFigure);

%% TEST case: Seconds may be given per step
figNum = 20006;
titleString = sprintf('TEST case: Seconds may be given per step');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
panels(2).Seconds = [0.1 0.2 0.3 0.4];
demoFigure = fcn_BoundedAStar_demoPanels(panels, PlaySpeed=1000, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
assert(3==state.Panel && 2==state.Step);

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: Wrong panels and options are errors
figNum = 20007;
titleString = sprintf('TEST case: Wrong panels and options are errors');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figure(figNum); close(figNum);

drawCounter = containers.Map('KeyType','char','ValueType','double');
goodPanels = fcn_INTERNAL_threePanels(drawCounter);
badCases = {
    {struct('Lines',{{'x'}})},                      'BoundedAStar:demoPanels:badPanels';  % fields missing
    {fcn_INTERNAL_setField(goodPanels,1,'Nsteps',0)}, 'BoundedAStar:demoPanels:badPanels';  % no steps
    {fcn_INTERNAL_setField(goodPanels,2,'Seconds',[1 2])}, 'BoundedAStar:demoPanels:badPanels'; % wrong number of Seconds
    {fcn_INTERNAL_setField(goodPanels,1,'DrawFcn','draw')}, 'BoundedAStar:demoPanels:badPanels'; % not a function
    {goodPanels, 'StartPanel', 4},                  'BoundedAStar:demoPanels:badOption';  % past the last panel
    {goodPanels, 'PlaySpeed', 0},                   'BoundedAStar:demoPanels:badOption'};
for ith_case = 1:size(badCases,1)
    flag_errored = false;
    try
        fcn_BoundedAStar_demoPanels(badCases{ith_case,1}{:}, 'AutoPlay', false, 'WaitAtEnd', false, 'FigNum', figNum);
    catch ME
        flag_errored = true;
        assert(strcmp(ME.identifier, badCases{ith_case,2}));
    end
    assert(flag_errored);
end
close all;

% Make sure plot did NOT stay open
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% TEST case: Slower and faster change the speed without pausing
figNum = 20008;
titleString = sprintf('TEST case: Slower and faster change the speed without pausing');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
speedHandle = findobj(demoFigure,'Tag','demoPanels_speed');
assert(strcmp(get(speedHandle,'String'), '1.0x'));

% Faster: up the ladder 1, 1.5, 2, 3, 4, and it stays at 4
expectedSpeeds = [1.5 2 3 4 4];
for ith_press = 1:numel(expectedSpeeds)
    fcn_INTERNAL_press(demoFigure, 'demoPanels_faster');
    state = getappdata(demoFigure, 'demoPanelsState');
    assert(expectedSpeeds(ith_press)==state.PlaySpeed);
end
assert(strcmp(get(speedHandle,'String'), '4.0x'));
% Slower: down to 0.25, and it stays there
for ith_press = 1:10
    fcn_INTERNAL_press(demoFigure, 'demoPanels_slower');
end
state = getappdata(demoFigure, 'demoPanelsState');
assert(0.25==state.PlaySpeed);
assert(strcmp(get(speedHandle,'String'), '0.25x'));
% The place did not move, nothing was redrawn, and playing was not changed
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 1]) && ~state.IsPlaying);
assert(1==drawCounter('2'));
% While playing, a speed change does not pause
fcn_INTERNAL_press(demoFigure, 'demoPanels_play');
fcn_INTERNAL_press(demoFigure, 'demoPanels_faster');
state = getappdata(demoFigure, 'demoPanelsState');
assert(state.IsPlaying && abs(state.PlaySpeed-1/3) < 1E-12);
% A speed off the ladder (as a test's 1000) moves to the nearest rung
demoFigure = fcn_BoundedAStar_demoPanels(panels, PlaySpeed=1000, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
fcn_INTERNAL_press(demoFigure, 'demoPanels_slower');
state = getappdata(demoFigure, 'demoPanelsState');
assert(4==state.PlaySpeed);

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: Tiles a step makes are cleared before the next step
figNum = 20009;
titleString = sprintf('TEST case: Tiles a step makes are cleared before the next step');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
% Panel 2 draws its steps as two tiles, hiding the main axes
panels(2).DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawTiles(axesHandle, stepIndex);
demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
mainAxes = state.Axes;
assert(2==numel(findall(demoFigure,'Type','axes','Tag','demoPanels_tile')));
assert(strcmp(get(mainAxes,'Visible'),'off'));
% The next step of the same panel: still two tiles, not four
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(2==numel(findall(demoFigure,'Type','axes','Tag','demoPanels_tile')));
% The next panel draws into the main axes: no tiles, main axes shown
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(isempty(findall(demoFigure,'Type','axes','Tag','demoPanels_tile')));
assert(strcmp(get(mainAxes,'Visible'),'on'));
assert(~isempty(get(mainAxes,'Children')));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: Close, q and Escape close the figure
figNum = 20010;
titleString = sprintf('TEST case: Close, q and Escape close the figure');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
% The Close button is the last of the eight, and closes the figure
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
assert(strcmp(get(findobj(demoFigure,'Tag','demoPanels_close'),'UserData'), 'close')); % the cross icon
assert(startsWith(get(findobj(demoFigure,'Tag','demoPanels_close'),'TooltipString'), 'Close'));
fcn_INTERNAL_press(demoFigure, 'demoPanels_close');
assert(~ishghandle(demoFigure));
% The q key closes it
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
keyFcn = get(demoFigure, 'WindowKeyPressFcn');
keyFcn(demoFigure, struct('Key','q','Character','q'));
assert(~ishghandle(demoFigure));
% The Escape key closes it
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
keyFcn = get(demoFigure, 'WindowKeyPressFcn');
keyFcn(demoFigure, struct('Key','escape'));
assert(~ishghandle(demoFigure));

% Make sure plot did NOT stay open
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% TEST case: The progress bar shows the place, and a click jumps to a step
figNum = 20011;
titleString = sprintf('TEST case: The progress bar shows the place, and a click jumps to a step');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter); % 1, 4 and 2 steps: 7 in all
demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
progressAxes = findall(demoFigure,'Tag','demoPanels_progress');
assert(isscalar(progressAxes) && strcmp(get(progressAxes,'HandleVisibility'),'off'));
assert(isequal(get(progressAxes,'XLim'), [0 7]));
% Panel 2, step 1 is step 2 of 7: the marker box is centered on its dot
% (x = 1.5), and two dots (steps 1 and 2) are black, five grey
markerBox = findall(progressAxes,'Tag','demoPanels_progressMarker');
markerPosition = get(markerBox,'Position');
assert(abs(markerPosition(1) + markerPosition(3)/2 - 1.5) < 1E-9, 'the marker box is not on the current step''s dot');
dotLines = findall(progressAxes,'Type','line','Marker','o');
blackDots = dotLines(arrayfun(@(dotLine) isequal(get(dotLine,'MarkerFaceColor'), [0 0 0]), dotLines));
assert(isequal(get(blackDots,'XData'), [0.5 1.5]));
% A tick between panels: after steps 1 and 5
tickLines = findall(progressAxes,'Type','line','Marker','none');
tickXs = sort(arrayfun(@(tickLine) tickLine.XData(1), tickLines));
assert(isequal(tickXs(:)', [1 5]));
% A click at x = 5.3 (inside step 6) jumps to panel 3, step 1, paused (a
% click's event data carries its point as IntersectionPoint)
clickFcn = get(progressAxes,'ButtonDownFcn');
clickFcn(progressAxes, struct('IntersectionPoint', [5.3 0.5 0]));
assert(isequal(fcn_INTERNAL_where(demoFigure), [3 1]));
state = getappdata(demoFigure, 'demoPanelsState');
assert(~state.IsPlaying);
markerPosition = get(findall(progressAxes,'Tag','demoPanels_progressMarker'),'Position');
assert(abs(markerPosition(1) + markerPosition(3)/2 - 5.5) < 1E-9);
% A click past either end goes to the first or last step
clickFcn(progressAxes, struct('IntersectionPoint', [-3 0.5 0]));
assert(isequal(fcn_INTERNAL_where(demoFigure), [1 1]));
clickFcn(progressAxes, struct('IntersectionPoint', [99 0.5 0]));
assert(isequal(fcn_INTERNAL_where(demoFigure), [3 2]));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: A demo menu's session speed carries from demo to demo
figNum = 20012;
titleString = sprintf('TEST case: A demo menu''s session speed carries from demo to demo');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
% For automatic testing only: what fcn_BoundedAStar_demoMenu sets while it is
% open, here at 2x
setappdata(groot, 'demoPanelsSessionSpeed', 2);
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
assert(2==state.PlaySpeed, 'the demo did not start at the session speed');
assert(strcmp(get(findobj(demoFigure,'Tag','demoPanels_speed'),'String'), '2.0x'));
% A speed change is written back, for the next demo
fcn_INTERNAL_press(demoFigure, 'demoPanels_faster');
assert(3==getappdata(groot, 'demoPanelsSessionSpeed'));
% A PlaySpeed given to the call wins over the session's
demoFigure = fcn_BoundedAStar_demoPanels(panels, PlaySpeed=1000, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
assert(1000==state.PlaySpeed);
% With no menu session, the default 1.0x
rmappdata(groot, 'demoPanelsSessionSpeed');
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
assert(1==state.PlaySpeed);
fcn_INTERNAL_press(demoFigure, 'demoPanels_faster');
assert(~isappdata(groot, 'demoPanelsSessionSpeed'), 'a speed change made a session speed with no menu open');

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: The plot box stays put when a legend appears
figNum = 20013;
titleString = sprintf('TEST case: The plot box stays put when a legend appears');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Panel 1 draws no legend; panel 2 adds a long legend outside the axes
panels = struct('Lines', {{'No legend'}, {'A long legend outside the axes'}}, 'Nsteps', {1, 1}, 'Seconds', {0.5, 0.5}, ...
    'DrawFcn', {@(axesHandle, stepIndex) fcn_INTERNAL_drawWithLegend(axesHandle, false), ...
    @(axesHandle, stepIndex) fcn_INTERNAL_drawWithLegend(axesHandle, true)});
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
boxWithoutLegend = get(state.Axes, 'InnerPosition');
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(~isempty(findobj(demoFigure, 'Type', 'legend')), 'panel 2 drew no legend');
boxWithLegend = get(state.Axes, 'InnerPosition');
assert(max(abs(boxWithLegend - boxWithoutLegend)) < 1E-9, 'the plot box moved when the legend appeared');
% The plot box is centered, and the legend sits below it, centered
% (Sean, Q057 A)
assert(abs(boxWithLegend(1) + boxWithLegend(3)/2 - 0.5) < 1E-9, 'the plot box is not centered');
legendBox = get(findobj(demoFigure, 'Type', 'legend'), 'Position');
assert(legendBox(2) + legendBox(4) < boxWithLegend(2), 'the legend is not below the plot box');
assert(abs(legendBox(1) + legendBox(3)/2 - 0.5) < 0.01, 'the legend is not centered');
assert(strcmp(get(findobj(demoFigure, 'Type', 'legend'), 'Orientation'), 'horizontal'));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: Marks in a long animation show on the bar, and a click near one lands on it
figNum = 20014;
titleString = sprintf('TEST case: Marks in a long animation show on the bar, and a click near one lands on it');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Panel 1 is one still step; panel 2 a 200-frame animation with marks at
% frames 40, 100 and 160 (steps 41, 101 and 161 of the whole demo)
panels = struct('Lines', {{'A still'}, {'A long animation'}}, 'Nsteps', {1, 200}, 'Seconds', {0.5, 0.02}, ...
    'DrawFcn', {@(axesHandle, stepIndex) fcn_INTERNAL_drawSquare(axesHandle, 0), ...
    @(axesHandle, stepIndex) fcn_INTERNAL_drawSquare(axesHandle, 0.002*stepIndex)}, ...
    'Marks', {[], [40 100 160]});
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
progressAxes = findall(demoFigure,'Tag','demoPanels_progress');
% Three marks, at x = step - 0.5
markLines = findall(progressAxes,'Tag','demoPanels_progressMark');
markXs = sort(arrayfun(@(markLine) markLine.XData(1), markLines));
assert(isequal(markXs(:)', [40.5 100.5 160.5]), 'the marks are not at their steps');
% 201 steps on a bar a few hundred pixels wide: no dot per step
assert(isempty(findall(progressAxes,'Type','line','Marker','o')), 'a long animation still shows a dot per step');
% A click 2 steps (a few pixels) from the middle mark lands exactly on it,
% paused
clickFcn = get(progressAxes,'ButtonDownFcn');
clickFcn(progressAxes, struct('IntersectionPoint', [102.4 0.5 0]));
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 100]), 'a click near a mark did not land on it');
state = getappdata(demoFigure, 'demoPanelsState');
assert(~state.IsPlaying);
% A click far from every mark goes to the step under it, as before
clickFcn(progressAxes, struct('IntersectionPoint', [130.2 0.5 0]));
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 130]), 'a click away from the marks did not go to the step under it');
% Marks outside a panel's steps are an error
badPanels = panels;
badPanels(2).Marks = [0 300];
errorID = '';
try
    fcn_BoundedAStar_demoPanels(badPanels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
catch thisError
    errorID = thisError.identifier;
end
assert(strcmp(errorID, 'BoundedAStar:demoPanels:badPanels'), 'marks outside the steps were not an error');

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: A map-axes (geoaxes) tile is cleared before the next step
% PlotRoad's latitude-longitude plots draw on map axes, which MATLAB lists
% as Type 'geoaxes', not 'axes'; the navigator deletes those tiles too
% (PlotRoad Q033 A).
figNum = 20015;
titleString = sprintf('TEST case: A map-axes (geoaxes) tile is cleared before the next step');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
% Panel 2 draws each step on one map tile, hiding the main axes
panels(2).DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawGeoTile(axesHandle, stepIndex);
demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
mainAxes = state.Axes;
assert(isscalar(findall(demoFigure,'Type','geoaxes','Tag','demoPanels_tile')));
% The next step of the same panel: still one map tile, not two
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(isscalar(findall(demoFigure,'Type','geoaxes','Tag','demoPanels_tile')), 'an old map tile was left behind');
% The next panel draws into the main axes: no map tile, main axes shown
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(isempty(findall(demoFigure,'Type','geoaxes','Tag','demoPanels_tile')), 'a map tile was left behind on the next panel');
assert(strcmp(get(mainAxes,'Visible'),'on'));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: A panel tile is kept between a panel's steps, and goes with the panel
% PlotRoad bug B007 (Q047 C): an animation on a map made a new map for
% every frame, which froze MATLAB on screen. A tile tagged
% 'demoPanels_panelTile' is kept while the panel stays, so the map is made
% once; it is deleted when the panel changes.
figNum = 20016;
titleString = sprintf('TEST case: A panel tile is kept between a panel''s steps, and goes with the panel');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
% Panel 2 (4 steps) makes its map tile once, then reuses it
panels(2).DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawPanelTile(axesHandle, stepIndex);
demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
firstTile = findall(demoFigure,'Type','geoaxes','Tag','demoPanels_panelTile');
assert(isscalar(firstTile), 'panel 2 did not make one panel tile');
% The next steps of the same panel: the same tile, not a new one
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
sameTile = findall(demoFigure,'Type','geoaxes','Tag','demoPanels_panelTile');
assert(isscalar(sameTile) && sameTile==firstTile, 'the panel tile was not kept between steps');
assert(isscalar(findobj(sameTile,'Tag','movingDot')), 'the moving dot was not redrawn once');
% The next panel: the panel tile goes, the main axes come back
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(isempty(findall(demoFigure,'Type','geoaxes','Tag','demoPanels_panelTile')), 'the panel tile stayed on the next panel');
state = getappdata(demoFigure, 'demoPanelsState');
assert(strcmp(get(state.Axes,'Visible'),'on'));
% Back into panel 2: a new tile is made
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousPanel');
assert(isscalar(findall(demoFigure,'Type','geoaxes','Tag','demoPanels_panelTile')));

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: Frames by the clock fill each step of a panel with a FrameFcn
% PlotRoad T008 (Sean, 2026-12-19 22:54): at 0.25x a replay "jumping from
% position to position more slowly ... a 2 out of 10", because a step was
% one still picture. With FrameFcn, the loop draws frames between one
% step and the next, with the fraction of the step the clock has reached
% (Q082 A).
figNum = 20017;
titleString = sprintf('TEST case: Frames by the clock fill each step of a panel with a FrameFcn');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Played at 1x from panel 2 (4 steps), then panel 3 (no FrameFcn). How many
% frames fit in a step depends on how fast the computer draws just then: in
% a new MATLAB, or beside other work, a 0.3 s step may have time for only
% one. So if a step gets fewer than 3 frames, the steps are made twice as
% long and played again. A player that draws no frames between the steps,
% or stops after one or two, gets too few at every length, and fails.
% Step 1 is not counted: the first drawing of a new figure may take the
% whole step's time, and drawing time counts toward the step
leastFrames = 3;
for stepSeconds = [0.3 0.6 1.2 2.4 4.8]
    drawCounter = containers.Map('KeyType','char','ValueType','double');
    frameLog = containers.Map('KeyType','char','ValueType','any');
    frameLog('frames') = zeros(0,2);   % one row per frame: [stepIndex fraction]
    panels = fcn_INTERNAL_threePanels(drawCounter);
    panels(2).Seconds = stepSeconds;
    panels(2).FrameFcn = @(axesHandle, stepIndex, fraction) fcn_INTERNAL_recordFrame(frameLog, stepIndex, fraction);
    demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, PlaySpeed=1, WaitAtEnd=false, FigNum=figNum);
    frames = frameLog('frames');
    framesPerStep = arrayfun(@(k) sum(frames(:,1)==k), 1:4);
    fprintf(1,'   frames per step of panel 2, at %.1f s per step: %s\n', stepSeconds, mat2str(framesPerStep));
    if all(framesPerStep(2:4) >= leastFrames)
        break
    end
end
assert(all(framesPerStep(2:4) >= leastFrames), 'a step had fewer than %.0f frames, even at %.1f s per step', leastFrames, stepSeconds);
state = getappdata(demoFigure, 'demoPanelsState');
assert(state.FrameCount==size(frames,1), 'FrameCount does not match the frames drawn');
for ith_step = 1:4
    stepFractions = frames(frames(:,1)==ith_step, 2);
    % Fractions between 0 and 1, and growing with the clock
    assert(all(stepFractions>0 & stepFractions<1), 'a fraction was outside 0 to 1');
    assert(all(diff(stepFractions)>0), 'the fractions did not grow with the clock');
end
% Panel 3 has no FrameFcn: no frames logged for any step past panel 2's 4
assert(all(frames(:,1)<=4));
% Each step's own drawing (DrawFcn) still happens once per step
assert(4==drawCounter('2'));
% A paused reader stepping gets DrawFcn only, no frames
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousPanel');
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(size(frameLog('frames'),1)==size(frames,1), 'stepping while paused drew frames');
% At a very high speed the step's time is used up by its drawing: no frames
frameLog('frames') = zeros(0,2);
demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, PlaySpeed=1000, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
assert(0==state.FrameCount && isempty(frameLog('frames')));
% A FrameFcn that is not a function handle is an error
flag_errored = false;
try
    fcn_BoundedAStar_demoPanels(fcn_INTERNAL_setField(panels,2,'FrameFcn','draw'), AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
catch ME
    flag_errored = true;
    assert(strcmp(ME.identifier, 'BoundedAStar:demoPanels:badPanels'));
end
assert(flag_errored);

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: Every step starts with a clean plot, and may have its own title
% VDClass W112: limits, scales, ticks, colours and labels set by one step
% were left over in the next, and a step's title was erased.
figNum = 20018;
titleString = sprintf('TEST case: Every step starts with a clean plot, and may have its own title');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Panel 1 changes the plot's look in many ways; panel 2 draws one line only
panels = struct('Lines', {{'A changed look'}, {'A plain line'}}, 'Nsteps', {1, 1}, 'Seconds', {0.5, 0.5}, ...
    'DrawFcn', {@(axesHandle, stepIndex) fcn_INTERNAL_drawChangedLook(axesHandle), ...
    @(axesHandle, stepIndex) fcn_INTERNAL_drawWithLegend(axesHandle, false)});
% By FigureTag, not by number: the figure then opens at a demo's own size.
% (One made by number has this computer's default size; in a short one, the
% title has less room under the narration, and the check below fails.)
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigureTag='test_demoPanels_cleanPlot');
mainAxes = getappdata(demoFigure, 'demoPanelsState').Axes;
plotBox = get(mainAxes, 'InnerPosition');
assert(strcmp(get(get(mainAxes,'Title'),'String'), 'A title of its own'), 'the step''s own title was erased');
% The title sits below the narration's box
assert(fcn_INTERNAL_titleRoom(demoFigure) >= -2, 'the title reaches into the narration');
% The next panel: none of it is left, and the plot box has not moved
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(strcmp(get(mainAxes,'YScale'),'linear') && strcmp(get(mainAxes,'YDir'),'normal'));
assert(strcmp(get(mainAxes,'XTickMode'),'auto') && strcmp(get(mainAxes,'DataAspectRatioMode'),'auto'));
assert(strcmp(get(mainAxes,'XGrid'),'off') && ~isequal(get(mainAxes,'XColor'), [1 0 0]));
assert(isempty(get(get(mainAxes,'Title'),'String')) && isempty(get(get(mainAxes,'XLabel'),'String')));
assert(max(abs(get(mainAxes,'InnerPosition') - plotBox)) < 1E-9, 'the plot box moved');

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));
close(demoFigure);

% In figures shorter than a demo's own, the title has room too
for figureHeight = [600 500 423]
    demoFigure = figure(figNum);
    set(demoFigure, 'Position', [100 100 703 figureHeight]);
    fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
    titleRoom = fcn_INTERNAL_titleRoom(demoFigure);
    fprintf(1,'   figure %.0f pixels tall: %.1f pixels between the title and the narration\n', demoFigure.Position(4), titleRoom);
    assert(titleRoom >= 0, 'the title reaches into the narration in a short figure');
    close(demoFigure);
end

%% TEST case: A legend with four rows stays clear of the x label
figNum = 20019;
titleString = sprintf('TEST case: A legend with four rows stays clear of the x label');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

panels = struct('Lines', {{'Many legend entries'}}, 'Nsteps', 1, 'Seconds', 0.5, ...
    'DrawFcn', @(axesHandle, stepIndex) fcn_INTERNAL_drawManyEntries(axesHandle));
% By FigureTag, not by number: the figure then opens at a demo's own size.
% (One made by number has this computer's default size, which may be wide
% enough for fewer rows, and a hidden figure is not laid out again when
% it is resized.)
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigureTag='test_demoPanels_legend');
mainAxes = getappdata(demoFigure, 'demoPanelsState').Axes;
legendHandle = get(mainAxes, 'Legend');
fprintf(1,'   %.0f entries in %.0f columns, %.0f points, figure %.0f x %.0f pixels\n', numel(legendHandle.String), ...
    legendHandle.NumColumns, legendHandle.FontSize, demoFigure.Position(3), demoFigure.Position(4));
assert(ceil(numel(legendHandle.String)/legendHandle.NumColumns) >= 4, 'this case no longer makes 4 rows');
drawnow;
legendPixels = getpixelposition(legendHandle);
labelHandle = get(mainAxes, 'XLabel');
set(labelHandle, 'Units', 'pixels');
axesPixels = getpixelposition(mainAxes);
labelBottom = axesPixels(2) + labelHandle.Extent(2);
fprintf(1,'   legend: %.0f points, top at %.0f pixels; the x label starts at %.0f\n', legendHandle.FontSize, legendPixels(2)+legendPixels(4), labelBottom);
assert(legendPixels(2)+legendPixels(4) <= labelBottom, 'the legend covers the x label');
assert(legendPixels(2) >= 172, 'the legend reaches into the control strip');

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));
close(demoFigure);

%% TEST case: Zoom controls show only on a panel that asks, and keep the zoom
figNum = 20020;
titleString = sprintf('TEST case: Zoom controls show only on a panel that asks, and keep the zoom');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% No panel asks: no zoom controls at all
drawCounter = containers.Map('KeyType','char','ValueType','double');
demoFigure = fcn_BoundedAStar_demoPanels(fcn_INTERNAL_threePanels(drawCounter), AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
assert(isempty(findall(demoFigure,'-regexp','Tag','^demoPanels_zoom')), 'zoom controls were made though no panel asked');

% Panel 1 still; panel 2 an animation whose limits move with each step
panels = struct('Lines', {{'A still'}, {'A moving view'}}, 'Nsteps', {1, 5}, 'Seconds', {0.5, 0.1}, ...
    'DrawFcn', {@(axesHandle, stepIndex) fcn_INTERNAL_drawMovingView(axesHandle, 0), ...
    @(axesHandle, stepIndex) fcn_INTERNAL_drawMovingView(axesHandle, stepIndex)}, ...
    'AnimationControls', {[], true});
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
mainAxes = getappdata(demoFigure, 'demoPanelsState').Axes;
zoomIn = findobj(demoFigure,'Tag','demoPanels_zoomIn');
assert(strcmp(get(zoomIn,'Visible'),'off'), 'zoom controls show on a panel that did not ask');
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(strcmp(get(zoomIn,'Visible'),'on'));
assert(isempty(mainAxes.Toolbar), 'MATLAB''s toolbar still shows beside the zoom controls');
% They sit inside the plot's top right corner
zoomPixels = getpixelposition(zoomIn);
axesPixels = getpixelposition(mainAxes);
assert(axesPixels(1)+axesPixels(3) - (zoomPixels(1)+zoomPixels(3)) >= 0 && axesPixels(1)+axesPixels(3) - (zoomPixels(1)+zoomPixels(3)) < 20);
assert(axesPixels(2)+axesPixels(4) - (zoomPixels(2)+zoomPixels(4)) >= 0 && axesPixels(2)+axesPixels(4) - (zoomPixels(2)+zoomPixels(4)) < 20);
% Step 1 shows [1 11]; zoom in twice (1.5x, 2x): half as wide, same middle
assert(isequal(get(mainAxes,'XLim'), [1 11]));
fcn_INTERNAL_press(demoFigure, 'demoPanels_zoomIn');
fcn_INTERNAL_press(demoFigure, 'demoPanels_zoomIn');
assert(strcmp(get(findobj(demoFigure,'Tag','demoPanels_zoomShown'),'String'), '2.0x'));
assert(max(abs(get(mainAxes,'XLim') - [3.5 8.5])) < 1E-9 && max(abs(get(mainAxes,'YLim') - [-0.5 0.5])) < 1E-9);
% The next step's view moves by 1, and keeps the zoom
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(max(abs(get(mainAxes,'XLim') - [4.5 9.5])) < 1E-9, 'the zoom was not kept, or was applied twice');
% The reader zooms and moves the plot with the mouse: kept too
set(mainAxes, 'XLim', [6 8], 'YLim', [0 0.4]); % for automatic testing only: what the scroll wheel does
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(max(abs(get(mainAxes,'XLim') - [7 9])) < 1E-9 && max(abs(get(mainAxes,'YLim') - [0 0.4])) < 1E-9, 'the reader''s own zoom was undone');
% Zooming out to 1.0x puts the view back where the demo sets it
for ith_press = 1:10
    if strcmp(get(findobj(demoFigure,'Tag','demoPanels_zoomShown'),'String'), '1.0x')
        break
    end
    fcn_INTERNAL_press(demoFigure, 'demoPanels_zoomOut');
end
assert(max(abs(get(mainAxes,'XLim') - [3 13])) < 1E-9 && max(abs(get(mainAxes,'YLim') - [-1 1])) < 1E-9);
% A zoom does not follow the reader to another panel and back
fcn_INTERNAL_press(demoFigure, 'demoPanels_zoomIn');
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousPanel');
assert(strcmp(get(zoomIn,'Visible'),'off') && isequal(get(mainAxes,'XLim'), [0 10]));
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(isequal(get(mainAxes,'XLim'), [1 11]));
% A wrong value is an error
flag_errored = false;
try
    fcn_BoundedAStar_demoPanels(fcn_INTERNAL_setField(panels,2,'AnimationControls','yes'), AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
catch ME
    flag_errored = strcmp(ME.identifier, 'BoundedAStar:demoPanels:badPanels');
end
assert(flag_errored);

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));

%% TEST case: A panel's own controls stay with it, and can have the step drawn again
figNum = 20021;
titleString = sprintf('TEST case: A panel''s own controls stay with it, and can have the step drawn again');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
panels(2).DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawOwnControl(axesHandle, stepIndex, drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, StartPanel=2, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
ownControl = findobj(demoFigure,'Tag','demoPanels_panelControl');
assert(isscalar(ownControl));
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(isequal(findobj(demoFigure,'Tag','demoPanels_panelControl'), ownControl), 'the panel''s control was not kept between steps');
% The redraw draws the same step again, and moves nothing
countBefore = drawCounter('2');
redrawStep = getappdata(demoFigure, 'demoPanelsRedraw');
redrawStep();
assert(drawCounter('2')==countBefore+1 && isequal(fcn_INTERNAL_where(demoFigure), [2 2]));
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextPanel');
assert(isempty(findobj(demoFigure,'Tag','demoPanels_panelControl')), 'the panel''s control stayed on the next panel');
% After the figure is closed, the redraw does nothing
close(demoFigure);
redrawStep();

%% TEST case: Frames by the clock keep the zoom
figNum = 20022;
titleString = sprintf('TEST case: Frames by the clock keep the zoom');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% The step's drawing presses zoom in once (as a reader would while it
% plays); every frame after it must show 1.5x, never more
frameLog = containers.Map('KeyType','char','ValueType','any');
frameLog('widths') = zeros(1,0);
panels = struct('Lines', {{'A moving view'}}, 'Nsteps', 3, 'Seconds', 0.3, ...
    'DrawFcn', @(axesHandle, stepIndex) fcn_INTERNAL_drawAndZoom(axesHandle, stepIndex), ...
    'FrameFcn', @(axesHandle, stepIndex, fraction) fcn_INTERNAL_moveView(axesHandle, stepIndex, fraction, frameLog), ...
    'AnimationControls', true);
demoFigure = fcn_BoundedAStar_demoPanels(panels, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
assert(state.FrameCount > 0, 'no frames were drawn');
assert(max(abs(state.ViewZoom - 1.5)) < 1E-9);
assert(abs(diff(get(state.Axes,'XLim')) - 10/1.5) < 1E-9, 'the zoom was lost, or applied more than once');
% Each frame function got the limits as the demo set them, not zoomed ones
assert(all(abs(frameLog('widths') - 10) < 1E-9), 'a frame was given zoomed limits');

% Make sure plot opened up
assert(~isempty(findobj(demoFigure,'Type','axes')));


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
% This function exists to show a figure, so it always makes one: an empty
% FigNum means "the figure with this Tag"
figNum = 80001;
fprintf(1,'Figure: %.0f: FAST mode, empty figNum\n',figNum);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, FigureTag='test_demoPanels_fast', PlaySpeed=1000, WaitAtEnd=false, FigNum=[]);
assert(strcmp(get(demoFigure,'Tag'),'test_demoPanels_fast'));
close(demoFigure);

%% Basic fast mode - NO FIGURE, FAST MODE
figNum = 80002;
fprintf(1,'Figure: %.0f: FAST mode, figNum=-1\n',figNum);

% FigNum=-1 skips the input checks; the panels are still shown
drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, FigureTag='test_demoPanels_fast', PlaySpeed=1000, WaitAtEnd=false, FigNum=-1);
state = getappdata(demoFigure, 'demoPanelsState');
assert(3==state.Panel && 2==state.Step);
close(demoFigure);

%% Compare speeds of normal mode and fast mode
figNum = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',figNum);

Niterations = 5;
drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);

normalTimer = tic;
for ith_test = 1:Niterations
    fcn_BoundedAStar_demoPanels(panels, FigureTag='test_demoPanels_speed', PlaySpeed=1000, WaitAtEnd=false, FigNum=[]);
end
slow_method = toc(normalTimer);

fastTimer = tic;
for ith_test = 1:Niterations
    fcn_BoundedAStar_demoPanels(panels, FigureTag='test_demoPanels_speed', PlaySpeed=1000, WaitAtEnd=false, FigNum=-1);
end
fast_method = toc(fastTimer);
close(findobj(groot,'Type','figure','Tag','test_demoPanels_speed'));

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

%% BUG case: no drawing inside a button's callback while the play loop runs; clicks during a drawing are queued
% Card #2 (bugs B006, a blank white Play button after a click, and B007,
% demo 7 locking MATLAB): on screen, every click drew the whole step inside
% the button's own callback, and nothing stopped a click from starting a
% second drawing while one was under way. Now, while the play loop runs,
% a click only asks for a redraw (the loop draws it), and a click during a
% drawing is queued. The loop itself cannot run in a hidden test (it ends
% at once with no one to press buttons), so its two flags are set here by
% hand, as the loop and a drawing set them.
figNum = 90001;
titleString = sprintf('BUG case: clicks only ask for a redraw while the loop runs or a drawing is under way');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
labelHandle = findobj(demoFigure, 'Tag', 'demoPanels_label');
labelBefore = get(labelHandle, 'String');

% (1) As if the play loop were running: the click moves the reader but
% does not draw; it asks the loop to
state = getappdata(demoFigure, 'demoPanelsState');
state.LoopRunning = true;
setappdata(demoFigure, 'demoPanelsState', state);
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
state = getappdata(demoFigure, 'demoPanelsState');
assert(isequal([state.Panel state.Step], [2 1]));   % moved
assert(state.NeedsRender);                           % asked for a redraw
assert(isequal(get(labelHandle, 'String'), labelBefore));   % not drawn in the callback

% (2) As if a drawing were under way (no loop): queued, not drawn
state.LoopRunning = false;
state.IsRendering = true;
state.NeedsRender = false;
setappdata(demoFigure, 'demoPanelsState', state);
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
state = getappdata(demoFigure, 'demoPanelsState');
assert(isequal([state.Panel state.Step], [2 2]) && state.NeedsRender);
assert(isequal(get(labelHandle, 'String'), labelBefore));

% (3) No loop and no drawing (the demo has returned): the click draws at
% once, and the request is answered
state.IsRendering = false;
setappdata(demoFigure, 'demoPanelsState', state);
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
state = getappdata(demoFigure, 'demoPanelsState');
assert(isequal([state.Panel state.Step], [2 3]) && ~state.NeedsRender && ~state.IsRendering);
assert(contains(get(labelHandle, 'String'), 'Panel 2 of 3, step 3'));
close(demoFigure);

%% BUG case: Play and Pause are swapped by showing one of two buttons, never by changing a picture
% Bug B006 (the Play button blank white after a click): Claude's on-screen
% runs (2026-12-19) showed it about half a second after each click once
% demo 7 had run, and never in a run where the button's picture was left
% unchanged. So Play and Pause are two stacked buttons; a click shows one
% and hides the other, and the Tag 'demoPanels_play' moves to the one shown.
figNum = 90002;
titleString = sprintf('BUG case: Play / Pause swaps two buttons; no button''s picture changes');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

drawCounter = containers.Map('KeyType','char','ValueType','double');
panels = fcn_INTERNAL_threePanels(drawCounter);
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
playFrame = findobj(demoFigure, 'Tag', 'demoPanels_playFrame');
bothButtons = findobj(playFrame, 'Style', 'pushbutton');
assert(numel(bothButtons)==2);
picturesBefore = get(bothButtons, 'CData');
shownBefore = findobj(demoFigure, 'Tag', 'demoPanels_play');
assert(strcmp(get(shownBefore,'UserData'), 'play') && strcmp(get(shownBefore,'Visible'), 'on'));
% Play: the other button is shown, with the Pause icon and the Tag
fcn_INTERNAL_press(demoFigure, 'demoPanels_play');
shownAfter = findobj(demoFigure, 'Tag', 'demoPanels_play');
assert(isscalar(shownAfter) && shownAfter~=shownBefore);
assert(strcmp(get(shownAfter,'UserData'), 'pause') && strcmp(get(shownAfter,'Visible'), 'on'));
assert(strcmp(get(shownBefore,'Visible'), 'off') && strcmp(get(shownBefore,'Tag'), 'demoPanels_playHidden'));
% Pause again: back to the first button
fcn_INTERNAL_press(demoFigure, 'demoPanels_play');
assert(findobj(demoFigure, 'Tag', 'demoPanels_play')==shownBefore);
% Neither button's picture ever changed
assert(isequal(get(bothButtons, 'CData'), picturesBefore));
close(demoFigure);

%% BUG case: Closing the figure while a step is being drawn is not an error
% The demo menu's Close (and the figure's own) can arrive while a demo is
% drawing: the rest of that drawing then has no figure to draw in.
figNum = 90003;
titleString = sprintf('BUG case: Closing the figure while a step is being drawn is not an error');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

panels = struct('Lines', {{'Closed while drawing'}}, 'Nsteps', 2, 'Seconds', 0.1, ...
    'DrawFcn', @(axesHandle, stepIndex) fcn_INTERNAL_drawAndClose(axesHandle, stepIndex));
% Closed at step 2, during play; then at step 1, before play starts
demoFigure = fcn_BoundedAStar_demoPanels(panels, WaitAtEnd=false, FigNum=figNum);
assert(~ishghandle(demoFigure));
panels.DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawAndClose(axesHandle, 2);
demoFigure = fcn_BoundedAStar_demoPanels(panels, WaitAtEnd=false, FigNum=figNum);
assert(~ishghandle(demoFigure));

%% BUG case: Steps do not get slower as an animation goes on
% Found while the zoom controls were written (2026-12-22): hiding MATLAB's
% own toolbar at each step left one more hidden toolbar behind every time,
% so a step that took 50 ms at first took 1.6 s after 180 steps.
figNum = 90004;
titleString = sprintf('BUG case: Steps do not get slower as an animation goes on');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% The check counts what a step leaves behind, as time alone is a poor
% measure: a step can take twice as long for a while with nothing wrong.
% (findall also finds hidden objects, such as MATLAB's own toolbars.)
numSteps = 40;
panels = struct('Lines', {{'A long animation'}}, 'Nsteps', numSteps, 'Seconds', 0.1, ...
    'DrawFcn', @(axesHandle, stepIndex) fcn_INTERNAL_drawMovingView(axesHandle, 0.05*stepIndex), 'AnimationControls', true);
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
stepSeconds = zeros(1, numSteps-1);
numObjects = zeros(1, numSteps-1);
for ith_step = 1:numSteps-1
    stepTimer = tic;
    fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
    stepSeconds(ith_step) = toc(stepTimer);
    numObjects(ith_step) = numel(findall(demoFigure));
end
fprintf(1,'   objects in the figure: %.0f after step 5, %.0f after step %.0f\n', numObjects(5), numObjects(end), numSteps);
assert(numObjects(end) == numObjects(5), 'steps leave objects behind, so the animation gets slower as it goes on');

% A wide limit on the time too, for a slowdown with some other cause
% (medians, so one slow step does not matter)
earlyStep = median(stepSeconds(3:12));
lateStep = median(stepSeconds(end-9:end));
fprintf(1,'   one step: %.0f ms early, %.0f ms late\n', 1000*earlyStep, 1000*lateStep);
assert(lateStep < 4*earlyStep, 'steps get slower as the animation goes on');
close(demoFigure);

%% BUG case: A color bar does not make the plot narrower at every step
% A color bar makes the plot narrower to fit beside it. The next step used
% to start from that narrower plot, so the plot shrank at every step until
% almost nothing was left (PlotRoad's request W040).
figNum = 90005;
titleString = sprintf('BUG case: A color bar does not make the plot narrower at every step');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Panel 1 has a color bar at each of its 6 steps; panel 2 has none
numSteps = 6;
panels = struct('Lines', {{'With a color bar'}, {'Without a color bar'}}, 'Nsteps', {numSteps, 1}, 'Seconds', 0.1, ...
    'DrawFcn', {@(axesHandle, stepIndex) fcn_INTERNAL_drawWithColorbar(axesHandle, true), ...
    @(axesHandle, stepIndex) fcn_INTERNAL_drawWithColorbar(axesHandle, false)});

% First in a figure too short for the plot to be placed between the text and
% the controls (300 pixels), then at the usual height. Each is a new figure:
% resizing one with a color bar in it lays the plot out again, at a moment
% the test cannot choose
set(figure(figNum), 'Position', [100 100 760 300]);
drawnow; pause(0.5); % the new size is settled before the demo opens
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
plotWidths = fcn_INTERNAL_widthsOfSteps(demoFigure, numSteps);
fprintf(1,'   short figure, plot width at each step: %s\n', sprintf('%.3f ', plotWidths));
flagShortKept = max(abs(plotWidths - plotWidths(1))) < 1E-6;

close(demoFigure);
set(figure(figNum), 'Position', [100 100 760 720]);
drawnow; pause(0.5);
demoFigure = fcn_BoundedAStar_demoPanels(panels, AutoPlay=false, WaitAtEnd=false, FigNum=figNum);
state = getappdata(demoFigure, 'demoPanelsState');
plotWidths = fcn_INTERNAL_widthsOfSteps(demoFigure, numSteps);
fprintf(1,'   usual figure, plot width at each step: %s\n', sprintf('%.3f ', plotWidths));
assert(max(abs(plotWidths - plotWidths(1))) < 1E-6, 'the plot changes width from step to step');
assert(flagShortKept, 'in a short figure, the plot changes width from step to step');
assert(plotWidths(1) < 0.8 - 1E-6, 'the color bar took no room, so this case tests nothing');

% The next panel, without a color bar, gets the whole plot box back
fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
assert(isequal(fcn_INTERNAL_where(demoFigure), [2 1]));
plotBox = get(state.Axes, 'InnerPosition');
assert(abs(plotBox(3) - 0.8) < 1E-6, 'the plot did not get its full width back');

% The reader widens the figure while a color bar is shown: the plot still
% leaves room for the bar, at once and at the next step (before, the plot
% took its full width, and the bar's label was cut off at the figure's edge)
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousStep');
set(demoFigure, 'Position', [100 100 900 720]);
drawnow; pause(0.5);
plotBox = get(state.Axes, 'InnerPosition');
widthResized = plotBox(3);
fcn_INTERNAL_press(demoFigure, 'demoPanels_previousStep');
plotBox = get(state.Axes, 'InnerPosition');
fprintf(1,'   after a resize: %.3f, and at the next step drawn: %.3f\n', widthResized, plotBox(3));
assert(widthResized < 0.77 && plotBox(3) < 0.77, 'after a resize, the plot leaves no room for the color bar');
close(demoFigure);

%% Fail conditions
if 1==0

    %% Fails because a panel has no DrawFcn
    badPanels.Lines = {'no drawing function'};
    badPanels.Nsteps = 1;
    badPanels.Seconds = 1;
    fcn_BoundedAStar_demoPanels(badPanels);

    %% Fails because StartPanel is past the last panel
    goodPanels.Lines = {'one panel'};
    goodPanels.Nsteps = 1;
    goodPanels.Seconds = 1;
    goodPanels.DrawFcn = @(axesHandle, stepIndex) {};
    fcn_BoundedAStar_demoPanels(goodPanels, StartPanel=2);

    %% Fails because the option name is misspelled
    fcn_BoundedAStar_demoPanels(goodPanels, Start=1);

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

%% fcn_INTERNAL_drawSquare
function stepLines = fcn_INTERNAL_drawSquare(axesHandle, cut)
% A 1 x 1 square with every wall moved in by cut, and the original square
% in gray
plot(axesHandle, [0 1 1 0 0], [0 0 1 1 0], '-', 'Color', [0.7 0.7 0.7]);
fill(axesHandle, cut + (1-2*cut)*[0 1 1 0], cut + (1-2*cut)*[0 0 1 1], [0.7 0.82 0.95]);
axis(axesHandle, 'equal');
axis(axesHandle, [-0.1 1.1 -0.1 1.1]);
stepLines = {sprintf('Cut %.2f', cut)};
end % Ends fcn_INTERNAL_drawSquare

%% fcn_INTERNAL_threePanels
function panels = fcn_INTERNAL_threePanels(drawCounter)
% Three panels of 1, 4 and 2 steps. Each draw adds 1 to drawCounter (a
% containers.Map, so the count is kept between calls) under the panel's
% number, draws one line, and returns one step line.
stepCounts = [1 4 2];
panelNames = {'Panel one','Panel two','Panel three'};
for ith_panel = 1:3
    panels(ith_panel).Lines = panelNames(ith_panel); %#ok<AGROW>
    panels(ith_panel).Nsteps = stepCounts(ith_panel); %#ok<AGROW>
    panels(ith_panel).Seconds = 0.5; %#ok<AGROW>
    panels(ith_panel).DrawFcn = @(axesHandle, stepIndex) fcn_INTERNAL_drawCounted(axesHandle, stepIndex, ith_panel, drawCounter); %#ok<AGROW>
end
end % Ends fcn_INTERNAL_threePanels

%% fcn_INTERNAL_drawCounted
function stepLines = fcn_INTERNAL_drawCounted(axesHandle, stepIndex, panelIndex, drawCounter)
% Counts the draw, draws one line with stepIndex points, says what it drew
% (A containers.Map is a handle: the caller sees the new count, although
% Code Analyzer reads these lines as unused assignments)
panelKey = sprintf('%.0f', panelIndex);
if isKey(drawCounter, panelKey)
    drawCounter(panelKey) = drawCounter(panelKey) + 1; %#ok<NASGU>
else
    drawCounter(panelKey) = 1; %#ok<NASGU>
end
plot(axesHandle, 1:stepIndex+1, panelIndex*ones(1,stepIndex+1), '.-');
stepLines = {sprintf('drawn: panel %.0f, step %.0f', panelIndex, stepIndex)};
end % Ends fcn_INTERNAL_drawCounted

%% fcn_INTERNAL_drawTiles
function stepLines = fcn_INTERNAL_drawTiles(axesHandle, stepIndex)
% Hides the main axes and draws two tiles side by side in its place, each
% tagged 'demoPanels_tile' so the navigator clears them
set(axesHandle, 'Visible', 'off');
demoFigure = ancestor(axesHandle, 'figure');
mainPosition = get(axesHandle, 'Position');
for ith_tile = 1:2
    tilePosition = [mainPosition(1) + (ith_tile-1)*mainPosition(3)/2, mainPosition(2), 0.45*mainPosition(3), mainPosition(4)];
    tileAxes = axes(demoFigure, 'Units', 'normalized', 'Position', tilePosition, 'Tag', 'demoPanels_tile');
    hold(tileAxes, 'on'); % without hold, plot resets the axes and its Tag
    plot(tileAxes, 1:stepIndex+1, ith_tile*ones(1,stepIndex+1), '.-');
end
stepLines = {sprintf('drawn: two tiles, step %.0f', stepIndex)};
end % Ends fcn_INTERNAL_drawTiles

%% fcn_INTERNAL_drawPanelTile
function stepLines = fcn_INTERNAL_drawPanelTile(axesHandle, stepIndex)
% Makes one map axes (geoaxes), tagged 'demoPanels_panelTile', the first
% time it is called in the panel, and reuses it after: only the moving dot
% (Tag 'movingDot') is deleted and drawn again. No basemap, so the test
% needs no internet.
set(axesHandle, 'Visible', 'off');
demoFigure = ancestor(axesHandle, 'figure');
panelTile = findall(demoFigure, 'Type', 'geoaxes', 'Tag', 'demoPanels_panelTile');
if isempty(panelTile)
    panelTile = geoaxes(demoFigure, 'Units', get(axesHandle,'Units'), 'Position', get(axesHandle,'InnerPosition'), ...
        'Basemap', 'none', 'Tag', 'demoPanels_panelTile');
    hold(panelTile, 'on');
end
delete(findobj(panelTile, 'Tag', 'movingDot'));
geoplot(panelTile, 40.86 + 0.001*stepIndex, -77.83, 'o', 'Tag', 'movingDot');
stepLines = {sprintf('drawn: the moving dot, step %.0f', stepIndex)};
end % Ends fcn_INTERNAL_drawPanelTile

%% fcn_INTERNAL_drawGeoTile
function stepLines = fcn_INTERNAL_drawGeoTile(axesHandle, stepIndex)
% Hides the main axes and draws one map axes (geoaxes) in its place,
% tagged 'demoPanels_tile' so the navigator clears it. No basemap, so the
% test needs no internet.
set(axesHandle, 'Visible', 'off');
demoFigure = ancestor(axesHandle, 'figure');
geoTile = geoaxes(demoFigure, 'Units', get(axesHandle,'Units'), 'Position', get(axesHandle,'InnerPosition'), ...
    'Basemap', 'none', 'Tag', 'demoPanels_tile');
hold(geoTile, 'on'); % without hold, geoplot resets the axes and its Tag
geoplot(geoTile, 40.86 + 0.001*(0:stepIndex), -77.83 + 0.001*(0:stepIndex), '.-');
stepLines = {sprintf('drawn: one map tile, step %.0f', stepIndex)};
end % Ends fcn_INTERNAL_drawGeoTile

%% fcn_INTERNAL_drawWithLegend
function stepLines = fcn_INTERNAL_drawWithLegend(axesHandle, flagLegend)
% A line, and (if asked) a legend with a long entry
plot(axesHandle, [0 1], [0 1], 'b-', 'DisplayName', 'A line with a long legend entry, to test the space it takes');
axis(axesHandle, [0 1 0 1]);
if flagLegend
    legend(axesHandle);
end
stepLines = {};
end % Ends fcn_INTERNAL_drawWithLegend

%% fcn_INTERNAL_drawChangedLook
function stepLines = fcn_INTERNAL_drawChangedLook(axesHandle)
% A line on axes whose look is changed in many ways, with a title
plot(axesHandle, [1 10], [1 100]);
axis(axesHandle, 'equal');
set(axesHandle, 'YScale', 'log', 'YDir', 'reverse', 'XTick', [1 2 5], 'XColor', [1 0 0]);
grid(axesHandle, 'on');
xlabel(axesHandle, 'an x label');
title(axesHandle, 'A title of its own');
stepLines = {};
end % Ends fcn_INTERNAL_drawChangedLook

%% fcn_INTERNAL_titleRoom
function titleRoom = fcn_INTERNAL_titleRoom(demoFigure)
% The pixels between the top of the plot's own title and the bottom of the
% narration's box; negative if the title reaches into the box
drawnow;
mainAxes = getappdata(demoFigure, 'demoPanelsState').Axes;
titleHandle = get(mainAxes, 'Title');
set(titleHandle, 'Units', 'pixels');
axesPixels = getpixelposition(mainAxes);
titleTop = axesPixels(2) + titleHandle.Extent(2) + titleHandle.Extent(4);
narrationPosition = get(findall(demoFigure,'Tag','demoPanels_narration'), 'Position');
figurePixels = getpixelposition(demoFigure);
titleRoom = narrationPosition(2)*figurePixels(4) - titleTop;
end % Ends fcn_INTERNAL_titleRoom

%% fcn_INTERNAL_drawManyEntries
function stepLines = fcn_INTERNAL_drawManyEntries(axesHandle)
% Eight lines with names so long that only two fit side by side, even with
% small text: a legend of four or more rows
for ith_line = 1:8
    plot(axesHandle, [0 1], ith_line*[1 1], 'DisplayName', sprintf('Line %.0f, with a name so long that only two of them fit side by side here', ith_line));
end
xlabel(axesHandle, 'The x label, which must stay readable');
legend(axesHandle);
stepLines = {};
end % Ends fcn_INTERNAL_drawManyEntries

%% fcn_INTERNAL_drawMovingView
function stepLines = fcn_INTERNAL_drawMovingView(axesHandle, viewStart)
% A wave, seen through limits 10 wide that start at viewStart
plot(axesHandle, 0:0.1:20, sin(0:0.1:20));
xlim(axesHandle, viewStart + [0 10]);
ylim(axesHandle, [-1 1]);
stepLines = {};
end % Ends fcn_INTERNAL_drawMovingView

%% fcn_INTERNAL_drawAndZoom
function stepLines = fcn_INTERNAL_drawAndZoom(axesHandle, stepIndex)
% As drawMovingView; at step 1, also presses zoom in, as a reader might
% while the step is being drawn
stepLines = fcn_INTERNAL_drawMovingView(axesHandle, stepIndex);
if 1==stepIndex
    fcn_INTERNAL_press(ancestor(axesHandle,'figure'), 'demoPanels_zoomIn');
end
end % Ends fcn_INTERNAL_drawAndZoom

%% fcn_INTERNAL_moveView
function frameLines = fcn_INTERNAL_moveView(axesHandle, stepIndex, fraction, frameLog)
% A FrameFcn that only moves the view along; notes how wide the limits were
% when it was called
frameLog('widths') = [frameLog('widths') diff(get(axesHandle,'XLim'))]; %#ok<NASGU>
xlim(axesHandle, stepIndex + fraction + [0 10]);
frameLines = {};
end % Ends fcn_INTERNAL_moveView

%% fcn_INTERNAL_drawOwnControl
function stepLines = fcn_INTERNAL_drawOwnControl(axesHandle, stepIndex, drawCounter)
% Counts the draw, and gives the panel a check box of its own, made once
stepLines = fcn_INTERNAL_drawCounted(axesHandle, stepIndex, 2, drawCounter);
demoFigure = ancestor(axesHandle, 'figure');
if isempty(findobj(demoFigure, 'Tag', 'demoPanels_panelControl'))
    uicontrol(demoFigure, 'Style', 'checkbox', 'String', 'Show more', 'Position', [100 280 90 20], 'Tag', 'demoPanels_panelControl');
end
end % Ends fcn_INTERNAL_drawOwnControl

%% fcn_INTERNAL_drawAndClose
function stepLines = fcn_INTERNAL_drawAndClose(axesHandle, stepIndex)
% At step 2, closes the figure, then goes on drawing into it
if 2==stepIndex
    delete(ancestor(axesHandle, 'figure'));
end
plot(axesHandle, [0 1], [0 1]);
stepLines = {};
end % Ends fcn_INTERNAL_drawAndClose

%% fcn_INTERNAL_drawWithColorbar
function stepLines = fcn_INTERNAL_drawWithColorbar(axesHandle, flagColorbar)
% Dots colored by their height, and (if asked) a color bar beside the plot
scatter(axesHandle, 1:10, 1:10, 40, 1:10, 'filled');
if flagColorbar
    colorbar(axesHandle);
end
stepLines = {};
end % Ends fcn_INTERNAL_drawWithColorbar

%% fcn_INTERNAL_widthsOfSteps
function plotWidths = fcn_INTERNAL_widthsOfSteps(demoFigure, numSteps)
% The plot's width (as a share of the figure's) at steps 1 to numSteps,
% pressing the next-step button in between
state = getappdata(demoFigure, 'demoPanelsState');
plotWidths = zeros(1, numSteps);
for ith_step = 1:numSteps
    if ith_step > 1
        fcn_INTERNAL_press(demoFigure, 'demoPanels_nextStep');
    end
    plotBox = get(state.Axes, 'InnerPosition');
    plotWidths(ith_step) = plotBox(3);
end
end % Ends fcn_INTERNAL_widthsOfSteps

%% fcn_INTERNAL_recordFrame
function frameLines = fcn_INTERNAL_recordFrame(frameLog, stepIndex, fraction)
% A FrameFcn for the tests: adds [stepIndex fraction] to frameLog (a
% containers.Map, a handle, so the caller sees the rows) and says what it
% drew
frameLog('frames') = [frameLog('frames'); stepIndex fraction]; %#ok<NASGU>
frameLines = {sprintf('frame: step %.0f, fraction %.2f', stepIndex, fraction)};
end % Ends fcn_INTERNAL_recordFrame

%% fcn_INTERNAL_press
function fcn_INTERNAL_press(demoFigure, buttonTag)
% Presses a button by calling its callback, as a click would
buttonHandle = findobj(demoFigure, 'Tag', buttonTag);
buttonCallback = get(buttonHandle, 'Callback');
buttonCallback(buttonHandle, []);
end % Ends fcn_INTERNAL_press

%% fcn_INTERNAL_where
function panelAndStep = fcn_INTERNAL_where(demoFigure)
% The panel and step shown, as [panel step]
state = getappdata(demoFigure, 'demoPanelsState');
panelAndStep = [state.Panel state.Step];
end % Ends fcn_INTERNAL_where

%% fcn_INTERNAL_setField
function panels = fcn_INTERNAL_setField(panels, panelIndex, fieldName, newValue)
% A copy of the panels with one field of one panel changed
panels(panelIndex).(fieldName) = newValue;
end % Ends fcn_INTERNAL_setField
