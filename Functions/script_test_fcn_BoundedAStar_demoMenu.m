% script_test_fcn_BoundedAStar_demoMenu.m
% tests fcn_BoundedAStar_demoMenu.m
%
% IVSG template: test script v1.2 (2026-12-12)

% REVISION HISTORY:
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - first write of the code (Templates W034)
% - each section makes its own test demos (fcn_INTERNAL_testSetup): the
%   % release check runs every section as a separate test, sharing
%   % nothing, so a setup section's variables were missing there
%
% 2026_12_17 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% (This entry was made in PlotRoad's copy of this test, and brought back
% here on 2026_12_22; Templates W043.)
% - TEST 20007 now expects Close to be active while a demo runs; new TEST
%   % 20010 (Close during Play all stops it), 20011 (the menu window's x
%   % closes the running demo too), 20012 (a panel demo opens beside the
%   % menu): PlotRoad bug B005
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

% For automatic testing only: each section makes its own test demos and
% list (fcn_INTERNAL_testSetup, at the end), because a release check runs
% every section of this script as a separate test, sharing nothing

%% Code demos start here
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%   _____                              ____   __    _____          _
%  |  __ \                            / __ \ / _|  / ____|        | |
%  | |  | | ___ _ __ ___   ___  ___  | |  | | |_  | |     ___   __| | ___
%  | |  | |/ _ \ '_ ` _ \ / _ \/ __| | |  | |  _| | |    / _ \ / _` |/ _ \
%  | |__| |  __/ | | | | | (_) \__ \ | |__| | |   | |___| (_) | (_| |  __/
%  |_____/ \___|_| |_| |_|\___|___/  \____/|_|    \_____\___/ \__,_|\___|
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

%% DEMO case: A menu of two demos; run the second, then close
figNum = 10001;
titleString = sprintf('DEMO case: A menu of two demos; run the second, then close');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

% For automatic testing only: start with no record of demos run
evalin('base', 'clear demoTestRecord');

% The call, exactly as you would type it:
%   testDemoList - the demos: script name, title, about how long
%   MenuTitle    - the line at the top of the menu
%   Responses    - for automatic testing only: the answers a person would
%                  give (2 runs the second demo, q closes the menu). Leave
%                  it out and the menu waits for clicks.
menuResult = fcn_BoundedAStar_demoMenu(testDemoList, MenuTitle='Test demos', Responses='2|q');

% For automatic testing only: check the results
assert(isequal(menuResult.DemosRun, {'script_demo_TestMenu_beta'}));
assert(isequal(menuResult.Shown, [false; true]));
assert(isequal(evalin('base','demoTestRecord'), {'B2'}));
% The menu closed itself when the answers ran out
assert(~ishghandle(menuResult.MenuFigure));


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

%% TEST case: The menu's buttons, marks and help line
figNum = 20001;
titleString = sprintf('TEST case: The menu''s buttons, marks and help line');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

menuResult = fcn_BoundedAStar_demoMenu(testDemoList, MenuTitle='Test demos', WaitForChoice=false, FigNum=figNum);
menuFigure = menuResult.MenuFigure;
% Layout M2 (D028): the title only; one row per demo, "Demo <n>: ...",
% left-justified; play all shows 1 -> 2; start over and Close are icons
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_title'),'String'), 'Test demos'));
assert(strcmp(get(menuFigure,'Name'), 'Test demos'));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_demo1'),'String'), 'Demo 1: The first test demo (about 1 s)'));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_demo2'),'String'), 'Demo 2: The second test demo (about 1 s)'));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_demo1'),'HorizontalAlignment'), 'left'));
assert(contains(get(findobj(menuFigure,'Tag','demoMenu_playAll'),'String'), ['1 ' char(8594) ' 2']));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_startOver'),'UserData'), 'startOver'));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_close'),'UserData'), 'close'));
% Close sits at the bottom right corner
menuPixels = getpixelposition(menuFigure);
closePixels = getpixelposition(findobj(menuFigure,'Tag','demoMenu_close'));
assert(menuPixels(3) - (closePixels(1)+closePixels(3)) <= 20 && closePixels(2) <= 20);
% Nothing shown yet: both marks are a grey "?"; demo 1, the next, has the
% bold blue outline and bold words; demo 2 a thin outline
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_mark1'),'UserData'), 'notYet'));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_mark1'),'String'), '?'));
assert(get(findobj(menuFigure,'Tag','demoMenu_row1'),'BorderWidth') >= 3);
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_demo1'),'FontWeight'), 'bold'));
assert(1==get(findobj(menuFigure,'Tag','demoMenu_row2'),'BorderWidth'));
% The status (bold) and the instructions are separate lines
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_status'),'String'), 'Status: no demo shown yet; next is demo 1.'));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_status'),'FontWeight'), 'bold'));
assert(startsWith(get(findobj(menuFigure,'Tag','demoMenu_help'),'String'), 'Click a demo'));
% A row or button only records the choice (the menu's loop runs it)
fcn_INTERNAL_press(menuFigure, 'demoMenu_demo2');
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, '2'));
fcn_INTERNAL_press(menuFigure, 'demoMenu_playAll');
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, 'a'));
fcn_INTERNAL_press(menuFigure, 'demoMenu_close');
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, 'q'));

% Make sure plot opened up
assert(isequal(get(menuFigure,'Number'),figNum));

%% TEST case: Enter leads through every demo, then closes the menu
figNum = 20002;
titleString = sprintf('TEST case: Enter leads through every demo, then closes the menu');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestRecord');
% Three Enters: demo 1, demo 2, then (all shown) close
printedText = evalc('menuResult = fcn_BoundedAStar_demoMenu(testDemoList, Responses=''||'');');
assert(isequal(menuResult.DemosRun, testDemoFiles));
assert(all(menuResult.Shown));
assert(isequal(evalin('base','demoTestRecord'), {'A1','B2'}));
% After each demo, the one command that runs it outside the menu
assert(contains(printedText, sprintf('The previous demonstration can be run outside the menu via the following command:\n    script_demo_TestMenu_alpha')));
assert(contains(printedText, sprintf('The previous demonstration can be run outside the menu via the following command:\n    script_demo_TestMenu_beta')));
assert(~ishghandle(menuResult.MenuFigure));

%% TEST case: Start over clears the marks; Play all runs every demo not yet shown
figNum = 20003;
titleString = sprintf('TEST case: Start over clears the marks; Play all runs every demo not yet shown');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestRecord');
evalc('menuResult = fcn_BoundedAStar_demoMenu(testDemoList, Responses=''1|s|a|q'');');
assert(isequal(menuResult.DemosRun, {'script_demo_TestMenu_alpha','script_demo_TestMenu_alpha','script_demo_TestMenu_beta'}));
assert(all(menuResult.Shown));
% Play all after demo 2 only: runs demo 1 alone
evalc('menuResult = fcn_BoundedAStar_demoMenu(testDemoList, Responses=''2|a'');');
assert(isequal(menuResult.DemosRun, {'script_demo_TestMenu_beta','script_demo_TestMenu_alpha'}));

%% TEST case: The memory file keeps the shown marks between runs
figNum = 20004;
titleString = sprintf('TEST case: The memory file keeps the shown marks between runs');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)
if isfile(memoryFile)
    delete(memoryFile); % for automatic testing only: start with no memory
end

evalc('fcn_BoundedAStar_demoMenu(testDemoList, MemoryFile=memoryFile, Responses=''2'');');
savedMemory = load(memoryFile, 'shownScripts');
assert(isequal(savedMemory.shownScripts, {'script_demo_TestMenu_beta'}));
% Opened again: demo 2 is done (dark grey row, thin outline, a green
% check), demo 1 is next (bold blue outline)
menuResult = fcn_BoundedAStar_demoMenu(testDemoList, MemoryFile=memoryFile, WaitForChoice=false, FigNum=figNum);
menuFigure = menuResult.MenuFigure;
assert(isequal(menuResult.Shown, [false; true]));
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_mark2'),'UserData'), 'done'));
assert(~isempty(get(findobj(menuFigure,'Tag','demoMenu_mark2'),'CData')));
assert(isequal(get(findobj(menuFigure,'Tag','demoMenu_row2'),'BackgroundColor'), [0.70 0.70 0.70]));
assert(1==get(findobj(menuFigure,'Tag','demoMenu_row2'),'BorderWidth'));
assert(get(findobj(menuFigure,'Tag','demoMenu_row1'),'BorderWidth') >= 3);
assert(strcmp(get(findobj(menuFigure,'Tag','demoMenu_status'),'String'), 'Status: demo 2 shown; next is demo 1.'));
% Make sure plot opened up (checked now: the runs below find this menu by
% its Tag, reuse it, and close it, as one menu should)
assert(isequal(get(menuFigure,'Number'),figNum));
% Start over empties the file too
evalc('fcn_BoundedAStar_demoMenu(testDemoList, MemoryFile=memoryFile, Responses=''s'');');
savedMemory = load(memoryFile, 'shownScripts');
assert(isempty(savedMemory.shownScripts));
% No memory file given: no file is read or written
memoryBefore = dir(memoryFile);
evalc('fcn_BoundedAStar_demoMenu(testDemoList, Responses=''1'');');
assert(isequal(dir(memoryFile), memoryBefore));
% A memory file made by something else (the old DebugTools menu used the
% same name): read as no marks, with no warning, and rewritten at the
% first change
answersSoFar = {'shown', ''}; % saved just below, as the old menu did
save(memoryFile, 'answersSoFar');
lastwarn('');
printedText = evalc('menuResult = fcn_BoundedAStar_demoMenu(testDemoList, MemoryFile=memoryFile, Responses=''2'');');
assert(isempty(lastwarn) && ~contains(printedText, 'Warning'));
assert(isequal(menuResult.Shown, [false; true]));
savedMemory = load(memoryFile, 'shownScripts');
assert(isequal(savedMemory.shownScripts, {'script_demo_TestMenu_beta'}));
% The open menu was reused and closed by those runs: still only one menu
assert(~ishghandle(menuFigure));

%% TEST case: The keyboard does what the buttons do
figNum = 20005;
titleString = sprintf('TEST case: The keyboard does what the buttons do');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

menuResult = fcn_BoundedAStar_demoMenu(testDemoList, WaitForChoice=false, FigNum=figNum);
menuFigure = menuResult.MenuFigure;
keyFcn = get(menuFigure, 'WindowKeyPressFcn');
keyFcn(menuFigure, struct('Key','2','Character','2'));
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, '2'));
keyFcn(menuFigure, struct('Key','return','Character',char(13)));
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, 'enter'));
keyFcn(menuFigure, struct('Key','a','Character','a'));
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, 'a'));
keyFcn(menuFigure, struct('Key','s','Character','s'));
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, 's'));
keyFcn(menuFigure, struct('Key','escape'));
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, 'q'));
% A number with no demo does nothing
keyFcn(menuFigure, struct('Key','7','Character','7'));
assert(strcmp(getappdata(menuFigure,'demoMenuState').Choice, 'q'));

% Make sure plot opened up
assert(isequal(get(menuFigure,'Number'),figNum));

%% TEST case: A demo that stops with an error does not stop the menu
figNum = 20006;
titleString = sprintf('TEST case: A demo that stops with an error does not stop the menu');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestRecord');
brokenList = [{'script_demo_TestMenu_broken', 'A demo that stops', 'about 1 s'}; testDemoList];
printedText = evalc('menuResult = fcn_BoundedAStar_demoMenu(brokenList, Responses=''1|2|q'');');
assert(contains(printedText, 'Demo 1 (script_demo_TestMenu_broken) stopped with an error:'));
assert(contains(printedText, 'This test demo always stops here.'));
assert(isequal(menuResult.DemosRun, {'script_demo_TestMenu_broken','script_demo_TestMenu_alpha'}));
assert(isequal(evalin('base','demoTestRecord'), {'A2'}));

%% TEST case: While a demo runs, its run arrow blinks and the rest waits
figNum = 20007;
titleString = sprintf('TEST case: While a demo runs, its run arrow blinks and the rest waits');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestPeek');
peekList = [{'script_demo_TestMenu_peek', 'A demo that looks at the menu', 'about 1 s'}; testDemoList];
evalc('menuResult = fcn_BoundedAStar_demoMenu(peekList, Responses=''1|q'');');
demoTestPeek = evalin('base', 'demoTestPeek');
assert(strcmp(demoTestPeek{1}, 'running'), 'the running demo''s mark is "%s"', demoTestPeek{1});
assert(strcmp(demoTestPeek{2}, 'Status: running demo 1.'));
assert(strcmp(demoTestPeek{3}, 'on'), 'Close was not active while a demo ran (bug B005: the reader could not stop the demos)');
assert(1==demoTestPeek{4}, 'no blink timer while the demo ran');
% Afterward the timer is gone and the demo is marked done
assert(isempty(timerfindall('Name','demoMenu_blink')), 'the blink timer was left behind');
assert(isequal(menuResult.Shown, [true; false; false]));
evalin('base', 'clear demoTestPeek');

%% TEST case: The speed set in one demo carries to the next from the menu
figNum = 20008;
titleString = sprintf('TEST case: The speed set in one demo carries to the next from the menu');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestSpeeds');
speedList = {'script_demo_TestMenu_speed', 'A demo that sets the speed', 'about 1 s'};
% Run it twice from the menu: the first run starts at 1x and sets 3x; the
% second starts at 3x
evalc('fcn_BoundedAStar_demoMenu(speedList, Responses=''1|1|q'');');
assert(isequal(evalin('base','demoTestSpeeds'), [1 3]), 'the speed did not carry to the next demo');
% Once the menu closes, there is no session speed (a demo run on its own
% starts at 1x)
assert(~isappdata(groot, 'demoPanelsSessionSpeed'), 'the session speed was left behind');
evalin('base', 'clear demoTestSpeeds');

%% TEST case: Wrong inputs and choices are errors
figNum = 20009;
titleString = sprintf('TEST case: Wrong inputs and choices are errors');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

badCases = {
    {{'only one column'}},                         'BoundedAStar:demoMenu:badList';
    {testDemoList(:,1:2)},                         'BoundedAStar:demoMenu:badList';
    {testDemoList, 'Responses', 3},                'BoundedAStar:demoMenu:badOption';
    {testDemoList, 'Responses', 'x'},              'BoundedAStar:demoMenu:badChoice';
    {testDemoList, 'Responses', '3'},              'BoundedAStar:demoMenu:badChoice'};
for ith_case = 1:size(badCases,1)
    flag_errored = false;
    try
        fcn_BoundedAStar_demoMenu(badCases{ith_case,1}{:});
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

%% TEST case: Close while a demo runs stops it, stops Play all, and closes the menu
% Bug B005 (Sean, 2026-12-17 04:06): "every time I try to close an
% individual demo's figure, it auto-advances into the next one, locking me
% out of the ability to stop anything ... The main demo's Quit "X" should
% always be active, even when demo scripts are running." The test demo
% script_demo_TestMenu_quitter opens its own figure (as a panel demo does,
% tagged with its script name), presses the menu's Close button while it
% runs, and records whether its figure is still open afterward.
figNum = 20010;
titleString = sprintf('TEST case: Close while a demo runs stops it, stops Play all, and closes the menu');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestRecord demoTestQuitter');
quitList = [{'script_demo_TestMenu_quitter', 'A demo during which the reader presses Close', 'about 1 s'}; testDemoList];
% Play all: the quitter runs first and presses Close; the other two must not run
evalc('menuResult = fcn_BoundedAStar_demoMenu(quitList, Responses=''a'');');
demoTestQuitter = evalin('base', 'demoTestQuitter');
assert(strcmp(demoTestQuitter{1}, 'on'), 'Close was not active while the demo ran');
assert(~demoTestQuitter{2}, 'pressing Close left the running demo''s figure open');
assert(isequal(menuResult.DemosRun, {'script_demo_TestMenu_quitter'}), 'Play all went on to the next demo after Close');
assert(~evalin('base', 'exist(''demoTestRecord'',''var'')'), 'a later demo ran after Close');
assert(~ishghandle(menuResult.MenuFigure), 'the menu stayed open after Close');
assert(isempty(timerfindall('Name','demoMenu_blink')), 'the blink timer was left behind');
evalin('base', 'clear demoTestQuitter');

% Make sure plot did NOT stay open
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% TEST case: Closing the menu's window while a demo runs closes the demo too
% Bug B005 (Sean, 2026-12-17 04:08): "I can close the main demo screen and
% it leaves the subscreen figures open". The test demo
% script_demo_TestMenu_closer opens its own figure, then closes the menu's
% window as its x would (the window's CloseRequestFcn), and records which
% figures are still open.
figNum = 20011;
titleString = sprintf('TEST case: Closing the menu''s window while a demo runs closes the demo too');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestRecord demoTestCloser');
closerList = [{'script_demo_TestMenu_closer', 'A demo during which the reader closes the menu window', 'about 1 s'}; testDemoList];
evalc('menuResult = fcn_BoundedAStar_demoMenu(closerList, Responses=''a'');');
demoTestCloser = evalin('base', 'demoTestCloser');
assert(~demoTestCloser{1}, 'closing the menu window left the running demo''s figure open');
assert(~demoTestCloser{2}, 'the menu window did not close');
assert(isequal(menuResult.DemosRun, {'script_demo_TestMenu_closer'}), 'Play all went on after the menu window was closed');
assert(~evalin('base', 'exist(''demoTestRecord'',''var'')'), 'a later demo ran after the menu window was closed');
assert(~isappdata(groot, 'demoMenuFigure'), 'the menu left its figure on groot');
evalin('base', 'clear demoTestCloser');

% Make sure plot did NOT stay open
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% TEST case: A panel demo run from the menu opens beside the menu, not over it
% Bug B005 (Sean, 2026-12-17 04:08): "it allows each demo figure to be
% plotted on top of the main demo panel, and so there's no way to get to
% the main demo panel". The test demo script_demo_TestMenu_beside plays
% one panel through fcn_BoundedAStar_demoPanels and records both figures'
% places and the screens.
figNum = 20012;
titleString = sprintf('TEST case: A panel demo run from the menu opens beside the menu, not over it');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
[testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup(); %#ok<ASGLU> for automatic testing only (the same line in every section)

evalin('base', 'clear demoTestBeside');
besideList = {'script_demo_TestMenu_beside', 'A panel demo', 'about 1 s'};
evalc('fcn_BoundedAStar_demoMenu(besideList, Responses=''1|q'');');
demoTestBeside = evalin('base', 'demoTestBeside');
menuPixels = demoTestBeside{1};
demoPixels = demoTestBeside{2};
monitors = demoTestBeside{3};
% Which screen the menu is on, and whether it has room for both side by side
menuCenterX = menuPixels(1) + menuPixels(3)/2;
onMonitor = find(menuCenterX >= monitors(:,1) & menuCenterX < monitors(:,1)+monitors(:,3), 1);
if isempty(onMonitor)
    onMonitor = 1;
end
screen = monitors(onMonitor,:);
flagRoom = (menuPixels(1)+menuPixels(3)+16+demoPixels(3) <= screen(1)+screen(3)) || (menuPixels(1)-16-demoPixels(3) >= screen(1));
flagApart = (demoPixels(1) >= menuPixels(1)+menuPixels(3)) || (demoPixels(1)+demoPixels(3) <= menuPixels(1));
if flagRoom
    assert(flagApart, 'the demo figure [%s] overlaps the menu [%s]', num2str(demoPixels), num2str(menuPixels));
else
    % No room on this screen: the demo sits as far right as it can, so
    % the menu's left side stays uncovered
    assert(demoPixels(1) > menuPixels(1), 'with no room, the demo figure still covers the menu''s left side');
end
close(findall(groot, 'Type', 'figure', 'Tag', 'script_demo_TestMenu_beside'));
evalin('base', 'clear demoTestBeside');

% Make sure plot did NOT stay open
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));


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
% This function exists to show a menu, so it always makes a figure: an
% empty FigNum means "the figure with this Tag"
figNum = 80001;
fprintf(1,'Figure: %.0f: FAST mode, empty figNum\n',figNum);
testDemoList = fcn_INTERNAL_testSetup(); % for automatic testing only

menuResult = fcn_BoundedAStar_demoMenu(testDemoList, FigureTag='test_demoMenu_fast', WaitForChoice=false, FigNum=[]);
assert(strcmp(get(menuResult.MenuFigure,'Tag'),'test_demoMenu_fast'));
close(menuResult.MenuFigure);

%% Basic fast mode - NO FIGURE, FAST MODE
figNum = 80002;
fprintf(1,'Figure: %.0f: FAST mode, figNum=-1\n',figNum);
testDemoList = fcn_INTERNAL_testSetup(); %#ok<NASGU> for automatic testing only (used inside the evalc text)

% FigNum=-1 skips the input checks; the menu still works
evalin('base', 'clear demoTestRecord');
evalc('menuResult = fcn_BoundedAStar_demoMenu(testDemoList, Responses=''1|q'', FigNum=-1);');
assert(isequal(menuResult.DemosRun, {'script_demo_TestMenu_alpha'}));

%% Compare speeds of normal mode and fast mode
figNum = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',figNum);
testDemoList = fcn_INTERNAL_testSetup(); % for automatic testing only

Niterations = 5;

normalTimer = tic;
for ith_test = 1:Niterations
    fcn_BoundedAStar_demoMenu(testDemoList, FigureTag='test_demoMenu_speed', Responses='q', FigNum=[]);
end
slow_method = toc(normalTimer);

fastTimer = tic;
for ith_test = 1:Niterations
    fcn_BoundedAStar_demoMenu(testDemoList, FigureTag='test_demoMenu_speed', Responses='q', FigNum=-1);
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

    %% Fails because the list has two columns, not three
    fcn_BoundedAStar_demoMenu({'script_demo_BoundedAStar_measurePath', 'Measure a path'});

    %% Fails because 9 is not a demo of this menu
    fcn_BoundedAStar_demoMenu(testDemoList, Responses='9');

    %% Fails because the option name is misspelled
    fcn_BoundedAStar_demoMenu(testDemoList, Answers='1');

end

% For automatic testing only: take the temporary folder off the path, and
% the record out of the base workspace
[~, ~, testFolder] = fcn_INTERNAL_testSetup();
rmpath(testFolder);
evalin('base', 'clear demoTestRecord');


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

%% fcn_INTERNAL_press
function fcn_INTERNAL_press(menuFigure, controlTag)
% Presses a button, or clicks a demo's row, by calling its callback as a
% click would (a row's words click through their ButtonDownFcn)
controlHandle = findobj(menuFigure, 'Tag', controlTag);
controlCallback = get(controlHandle, 'Callback');
if isempty(controlCallback)
    controlCallback = get(controlHandle, 'ButtonDownFcn');
end
controlCallback(controlHandle, []);
end % Ends fcn_INTERNAL_press

%% fcn_INTERNAL_testSetup
function [testDemoList, testDemoFiles, testFolder, memoryFile] = fcn_INTERNAL_testSetup()
% For automatic testing only: tiny demo scripts in a temporary folder, put
% on the path; made once, and found again by every later section (a
% release check runs each section as a separate test). Two add their
% letter and the option number they were given (demoMenuChoice) to the
% base-workspace list demoTestRecord; one stops with an error; one looks
% at the menu while it runs (its mark, the status, the Close button, the
% blink timers); one records the menu session's speed, then sets 3x. They
% print nothing.
testFolder = fullfile(tempdir, 'test_fcn_BoundedAStar_demoMenu');
testDemoFiles = {'script_demo_TestMenu_alpha', 'script_demo_TestMenu_beta'};
testDemoList = {
    'script_demo_TestMenu_alpha', 'The first test demo',  'about 1 s';
    'script_demo_TestMenu_beta',  'The second test demo', 'about 1 s'};
memoryFile = fullfile(testFolder, 'answersSoFar_test.mat');
if ~isfolder(testFolder)
    mkdir(testFolder);
end
testDemoText = ['if ~exist(''demoTestRecord'',''var''), demoTestRecord = {}; end\n' ...
    'demoTestRecord{end+1} = [''%s'' demoMenuChoice];\n' ...
    'clear demoMenuChoice\n'];
testLetters = {'A', 'B'};
for ith_file = 1:2
    fcn_INTERNAL_writeDemo(testFolder, testDemoFiles{ith_file}, sprintf(testDemoText, testLetters{ith_file}));
end
fcn_INTERNAL_writeDemo(testFolder, 'script_demo_TestMenu_broken', sprintf('clear demoMenuChoice\nerror(''This test demo always stops here.'');\n'));
fcn_INTERNAL_writeDemo(testFolder, 'script_demo_TestMenu_peek', sprintf(['clear demoMenuChoice\n' ...
    'demoTestPeek = {get(findall(groot,''Tag'',''demoMenu_mark1''),''UserData''), ' ...
    'get(findall(groot,''Tag'',''demoMenu_status''),''String''), ' ...
    'get(findall(groot,''Tag'',''demoMenu_close''),''Enable''), ' ...
    'numel(timerfindall(''Name'',''demoMenu_blink''))};\n']));
fcn_INTERNAL_writeDemo(testFolder, 'script_demo_TestMenu_quitter', sprintf(['clear demoMenuChoice\n' ...
    'quitterFigure = figure(''Visible'',''off'',''Tag'',''script_demo_TestMenu_quitter'');\n' ...
    'closeButton = findall(groot,''Tag'',''demoMenu_close'');\n' ...
    'demoTestQuitter = {get(closeButton,''Enable'')};\n' ...
    'closeCallback = get(closeButton,''Callback''); closeCallback(closeButton, []);\n' ...
    'demoTestQuitter{2} = ishghandle(quitterFigure);\n' ...
    'clear quitterFigure closeButton closeCallback\n']));
fcn_INTERNAL_writeDemo(testFolder, 'script_demo_TestMenu_closer', sprintf(['clear demoMenuChoice\n' ...
    'closerFigure = figure(''Visible'',''off'',''Tag'',''script_demo_TestMenu_closer'');\n' ...
    'menuWindow = findall(groot,''Tag'',''fcn_BoundedAStar_demoMenu'');\n' ...
    'closeRequest = get(menuWindow,''CloseRequestFcn''); closeRequest(menuWindow, []);\n' ...
    'demoTestCloser = {ishghandle(closerFigure), ishghandle(menuWindow)};\n' ...
    'clear closerFigure menuWindow closeRequest\n']));
fcn_INTERNAL_writeDemo(testFolder, 'script_demo_TestMenu_beside', sprintf(['clear demoMenuChoice\n' ...
    'besidePanel = struct(''Lines'', {{''One panel''}}, ''Nsteps'', 1, ''Seconds'', 0.1, ''DrawFcn'', @(axesHandle, stepIndex) {});\n' ...
    'besideFigure = fcn_BoundedAStar_demoPanels(besidePanel, FigureTag=''script_demo_TestMenu_beside'', AutoPlay=false, WaitAtEnd=false);\n' ...
    'demoTestBeside = {getpixelposition(findall(groot,''Tag'',''fcn_BoundedAStar_demoMenu'')), getpixelposition(besideFigure), get(groot,''MonitorPositions'')};\n' ...
    'clear besidePanel besideFigure\n']));
fcn_INTERNAL_writeDemo(testFolder, 'script_demo_TestMenu_speed', sprintf(['clear demoMenuChoice\n' ...
    'if ~exist(''demoTestSpeeds'',''var''), demoTestSpeeds = []; end\n' ...
    'demoTestSpeeds(end+1) = getappdata(groot,''demoPanelsSessionSpeed'');\n' ...
    'setappdata(groot,''demoPanelsSessionSpeed'',3);\n']));
if ~contains(path, testFolder)
    addpath(testFolder);
end
rehash;
end % Ends fcn_INTERNAL_testSetup

%% fcn_INTERNAL_writeDemo
function fcn_INTERNAL_writeDemo(testFolder, scriptName, scriptText)
% Writes one test demo script, unless it is already there as written
scriptFile = fullfile(testFolder, [scriptName '.m']);
if isfile(scriptFile) && strcmp(fileread(scriptFile), scriptText)
    return
end
fileID = fopen(scriptFile, 'w');
fprintf(fileID, '%s', scriptText);
fclose(fileID);
end % Ends fcn_INTERNAL_writeDemo
