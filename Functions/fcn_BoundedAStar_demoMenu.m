function menuResult = fcn_BoundedAStar_demoMenu(demoList, options)
% fcn_BoundedAStar_demoMenu
% Shows a repo's demos as a menu in one figure: one button per demo, with
% its title and about how long it takes. Clicking a demo runs it (in the
% base workspace, so its results stay there), marks it "shown", and
% prints the one command that runs it outside the menu. The next demo not
% yet shown is marked "next"; Enter runs it, so pressing Enter again and
% again leads the reader through every demo. "Play all" runs every demo
% not yet shown, in order; "Start over" clears the marks; "Close" (or q,
% or Escape) closes the menu. A demo's number key runs it too.
%
% It needs nothing outside base MATLAB. It replaces the Command Window
% menu that used fcn_DebugTools_menuManageSelections (Templates W034, D024).
% Another repo copies it renamed fcn_<Repo>_demoMenu, with its error IDs
% renamed too, as for fcn_BoundedAStar_demoPanels.
%
% The menu waits in a loop, and runs each chosen demo from that loop (not
% from inside a button's callback), so a demo that waits for its own
% figure (fcn_BoundedAStar_demoPanels does) never runs inside the menu's
% callback.
%
% FORMAT:
%
%       menuResult = fcn_BoundedAStar_demoMenu(demoList, ...
%           (MenuTitle=menuTitle), (FigureTag=figureTag), ...
%           (MemoryFile=memoryFile), (Responses=responses), ...
%           (WaitForChoice=waitForChoice), (FigNum=figNum))
%
%      Optional inputs are given as Name=Value pairs after the required
%      input, in any order. Any option not given takes its default.
%
% INPUTS:
%
%      demoList: an N x 3 cell array, one row per demo: the script's name
%      (on the path), its title, and about how long it takes (text, such
%      as 'about 15 s').
%
%     (OPTIONAL INPUTS, given as Name=Value pairs)
%
%      MenuTitle: the title at the top of the menu, and the figure's name:
%      a title only, no instructions (those are at the bottom). Default is
%      'Demos'; a repo's main demo passes '<RepoShortName> demos'.
%
%      FigureTag: the Tag of the menu's figure. If a figure with this Tag
%      is open, it is reused (cleared). Default is
%      'fcn_BoundedAStar_demoMenu'.
%
%      MemoryFile: a .mat file that keeps the "shown" marks between runs
%      (read at the start, written after each change). Default is '' (no
%      memory: every demo starts unshown).
%
%      Responses: answers given in advance, for tests and hidden runs, as
%      one text separated by '|': a demo's number runs it, '' (nothing
%      between two bars) is Enter, 'a' is Play all, 's' is Start over, 'q'
%      is Close. For example '3|q' runs demo 3 then closes; '1|2|' runs
%      demos 1 and 2, then Enter. When given, the menu's figure is hidden,
%      the answers are used in order, and the function returns when they
%      run out (closing the menu). Default is '' (a person answers).
%
%      WaitForChoice: true to wait for the reader's choices until the menu
%      is closed; false to build the menu and return at once (for a test
%      that presses its buttons). Under matlab -batch with no Responses it
%      never waits, since no one can answer. Default is true.
%
%      FigNum: a figure number to use instead of the figure found by
%      FigureTag. Default is [] (use FigureTag). If set to -1, skips any
%      input checking or debugging (the menu is still shown).
%
% OUTPUTS:
%
%      menuResult: a structure with the fields
%         Shown      - N x 1 logical: which demos are marked shown
%         DemosRun   - the script names run, in order (a cell array)
%         MenuFigure - the menu's figure (deleted once the menu is closed)
%
%      While the menu is open, its figure's application data
%      'demoMenuState' holds the fields DemoList, Shown, Choice (the
%      choice waiting to be run: '' for none) and Running (the demo
%      running, 0 for none). Each demo's clickable words have the Tag
%      'demoMenu_demo<n>' (n = 1, 2, ...; a click runs its ButtonDownFcn),
%      its framed row 'demoMenu_row<n>', its mark 'demoMenu_mark<n>'
%      (UserData 'done', 'notYet' or 'running'); the buttons have the
%      Tags 'demoMenu_playAll', 'demoMenu_startOver' and 'demoMenu_close';
%      the status line 'demoMenu_status' and the instructions
%      'demoMenu_help', so a test can press them and read them.
%
% DEPENDENCIES:
%
%      fcn_BoundedAStar_demoIcon (this repo; nothing outside base MATLAB)
%
% EXAMPLES:
%
%       % Two demos: the scripts must be on the path
%       demoList = {
%           'script_demo_BoundedAStar_measurePath', 'Measure a path', 'about 15 s';
%           'script_demo_BoundedAStar_fastMode',    'Fast mode',      'about 10 s'};
%       fcn_BoundedAStar_demoMenu(demoList, MenuTitle='BoundedAStar demos');
%
%       See the script:
%       script_test_fcn_BoundedAStar_demoMenu for a full test suite, and the
%       demo menu in script_demo_BoundedAStar.
%
% This function was written on 2026_12_16 by S. Brennan
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code: a figure menu of the demos, in Templates' own code,
%   % to replace the Command Window menu of DebugTools (Templates W034,
%   % Sean's Q033 and Q037). It keeps what Sean liked in the old menu
%   % (T002): Enter runs the next demo not yet shown, and the shown marks
%   % are kept between runs.
% - Layout M2 (D028, Sean's mockup review 02:10-02:20): title only (default
%   % 'Demos'); rows left-justified as "Demo <n>: ..."; a green check or
%   % grey "?" at each row's left; done rows dark grey; a bold blue
%   % outline only on the next demo or the one running, which gets a
%   % blinking run arrow; icon buttons (play all "1 -> N", start over),
%   % Close at the bottom right; a bold status line, then the
%   % instructions below it.
% - A speed set in one demo carries to the next demo run from this menu;
%   % back to 1.0x when the menu closes (Sean, Q056 A)
%
% 2026_12_17 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% (This entry was made and tested in PlotRoad's copy of this function, and
% brought back here on 2026_12_22; PlotRoad's request W026, Templates W043.)
% - Close always works (PlotRoad bug B005; Sean, 2026-12-17 04:06: "The
%   % main demo's Quit "X" should always be active, even when demo
%   % scripts are running"): while a demo runs, Close (or q, or Escape)
%   % closes that demo's figure, stops Play all and closes the menu;
%   % before, Close was greyed out and Play all went on to the next demo
%   % whenever a demo's figure was closed
% - The menu window's own x does the same, so no demo window is left
%   % behind (B005)
% - While the menu is open, its figure is on groot as 'demoMenuFigure', so
%   % fcn_BoundedAStar_demoPanels opens each demo beside the menu, not over it
%   % (B005)
%
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Copied from Templates (release v1.10) and renamed for this repo
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Copied into BoundedAStar from the PlannerTools library, which had it from
%   % the IVSG template v1.10. Only the names changed

% TO-DO:
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu
% - if the demo helpers grow into a small self-contained set, move them
%   % to their own repo (for example DemoHelper; Sean, Templates Q026)


% Declare the inputs. This block only names the inputs and sets the
% option defaults: it has no class, size, or validator checks, so it
% adds little time to each call. The real input checks are in the
% gated section below, which can be skipped with FigNum=-1 or with
% the MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS environment variable.
arguments
    demoList
    options.MenuTitle = 'Demos'                       % Top line and figure name
    options.FigureTag = 'fcn_BoundedAStar_demoMenu'      % Tag of the menu's figure
    options.MemoryFile = ''                           % .mat file for the shown marks; '' for none
    options.Responses = ''                            % Answers given in advance, separated by |
    options.WaitForChoice = true                      % Wait for choices until the menu is closed
    options.FigNum = []                               % Figure to use; [] by tag, -1 for fast mode
end

%% Debugging and Input checks

% Check if flag_max_speed set. This occurs if the FigNum option is given
% a value of -1, which is not a valid figure number.
flag_max_speed = 0; % The default. This runs code with all error checking
if isequal(options.FigNum,-1)
    flag_do_debug = 0; % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
    flag_max_speed = 1;
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS");
    MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG);
        flag_check_inputs  = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS);
    end
end

% flag_do_debug = 1;

if flag_do_debug % If debugging is on, print on entry/exit to the function
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
    debug_figNum = 999978; %#ok<NASGU>
else
    debug_figNum = []; %#ok<NASGU>
end

%% check input arguments?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if 0==flag_max_speed
    if flag_check_inputs
        % The number of inputs and the option names are checked by the
        % arguments block above

        % Check the list: N x 3 cells of text, N at least 1
        if ~iscell(demoList) || isempty(demoList) || size(demoList,2)~=3 || ~all(cellfun(@(x) ischar(x) || isstring(x), demoList(:)))
            error('BoundedAStar:demoMenu:badList','demoList must be an N x 3 cell array of text: script name, title, about how long.');
        end

        % Check the options
        if ~(ischar(options.Responses) || isstring(options.Responses))
            error('BoundedAStar:demoMenu:badOption','The Responses option must be text, such as ''3|q''.');
        end
        if ~(ischar(options.MemoryFile) || isstring(options.MemoryFile))
            error('BoundedAStar:demoMenu:badOption','The MemoryFile option must be text: a file name, or '''' for none.');
        end
        if ~isscalar(options.WaitForChoice)
            error('BoundedAStar:demoMenu:badOption','The WaitForChoice option must be true or false.');
        end
    end
end

%% Main code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

flagScripted = ~isempty(char(options.Responses));
numDemos = size(demoList,1);

% The shown marks: from the memory file, if there is one with this list
state.DemoList = demoList;
state.Shown = false(numDemos,1);
state.Choice = '';
state.Running = 0; % the demo running now; 0 for none
state.QuitRequested = false; % Close pressed while a demo ran (bug B005)
state.MemoryFile = char(options.MemoryFile);
% (A file made by something else, such as the old DebugTools menu, which
% used the same name, is left unread: the marks then start empty and the
% file is rewritten at the first change.)
if ~isempty(state.MemoryFile) && isfile(state.MemoryFile)
    savedNames = whos('-file', state.MemoryFile);
    if any(strcmp({savedNames.name}, 'shownScripts'))
        savedMemory = load(state.MemoryFile, 'shownScripts');
        state.Shown = ismember(demoList(:,1), savedMemory.shownScripts);
    end
end

% The figure: by number if given, else the one with this menu's Tag.
% Hidden when the answers are given in advance.
if ~isempty(options.FigNum) && ~isequal(options.FigNum,-1)
    menuFigure = figure(options.FigNum);
    set(menuFigure,'Tag',options.FigureTag);
else
    menuFigure = findobj(groot, 'Type', 'figure', 'Tag', options.FigureTag);
    if isempty(menuFigure)
        if flagScripted
            menuFigure = figure('Tag', options.FigureTag, 'Visible', 'off');
        else
            menuFigure = figure('Tag', options.FigureTag);
        end
    else
        menuFigure = menuFigure(1);
    end
end
clf(menuFigure);
fcn_INTERNAL_makeControls(menuFigure, demoList, char(options.MenuTitle));
setappdata(menuFigure, 'demoMenuState', state);
set(menuFigure, 'WindowKeyPressFcn', @(figureHandle, keyEvent) fcn_INTERNAL_keyPressed(figureHandle, keyEvent));
% Closing the menu's window (its own x) also ends a running demo and any
% Play all, so no demo window is left behind (bug B005)
set(menuFigure, 'CloseRequestFcn', @(figureHandle, ~) fcn_INTERNAL_closeRequest(figureHandle));
fcn_INTERNAL_render(menuFigure);

% Demos run from this menu open their figures beside it, not over it, so
% its Close stays in reach (fcn_BoundedAStar_demoPanels reads this; removed
% when this function returns; bug B005)
setappdata(groot, 'demoMenuFigure', menuFigure);
removeMenuFigure = onCleanup(@() fcn_INTERNAL_removeGrootData('demoMenuFigure'));

demosRun = {};

% The menu session's playing speed: demos run from this menu start at the
% speed last set in any of them (fcn_BoundedAStar_demoPanels reads and writes
% it); it starts at 1.0x and is removed when this function returns
% (Sean, Q056 A)
setappdata(groot, 'demoPanelsSessionSpeed', 1);
removeSessionSpeed = onCleanup(@() fcn_INTERNAL_removeSessionSpeed());

if flagScripted
    % Answers given in advance: use them in order, then close the menu
    answerList = strsplit(char(options.Responses), '|', 'CollapseDelimiters', false);
    for ith_answer = 1:numel(answerList)
        try
            [demosRun, flagQuit] = fcn_INTERNAL_doChoice(menuFigure, strtrim(answerList{ith_answer}), demosRun);
        catch choiceError
            delete(menuFigure); % a wrong answer leaves no hidden menu behind
            rethrow(choiceError);
        end
        if ishghandle(menuFigure)
            state = getappdata(menuFigure, 'demoMenuState'); % the latest marks, for the output
        end
        if flagQuit || ~ishghandle(menuFigure)
            break
        end
    end
    if ishghandle(menuFigure)
        state = getappdata(menuFigure, 'demoMenuState');
        delete(menuFigure);
    end
elseif options.WaitForChoice && ~batchStartupOptionUsed
    % A person answers: wait for a choice, run it here (outside the
    % button's callback), and wait again, until the menu is closed
    while ishghandle(menuFigure)
        uiwait(menuFigure);
        if ~ishghandle(menuFigure)
            break
        end
        state = getappdata(menuFigure, 'demoMenuState');
        thisChoice = state.Choice;
        state.Choice = '';
        setappdata(menuFigure, 'demoMenuState', state);
        [demosRun, flagQuit] = fcn_INTERNAL_doChoice(menuFigure, thisChoice, demosRun);
        if ishghandle(menuFigure)
            state = getappdata(menuFigure, 'demoMenuState'); % the latest marks, for the output
        end
        if flagQuit && ishghandle(menuFigure)
            delete(menuFigure);
        end
    end
else
    % Build the menu and return (a test presses the buttons)
    state = getappdata(menuFigure, 'demoMenuState');
end

menuResult.Shown = state.Shown;
menuResult.DemosRun = demosRun;
menuResult.MenuFigure = menuFigure;

%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Nothing more to plot: the menu is the plot

if flag_do_debug
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end

end % Ends main function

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

%% fcn_INTERNAL_makeControls
function fcn_INTERNAL_makeControls(menuFigure, demoList, menuTitle)
% The menu, layout M2 (D028), in pixels from the top down; the figure is
% sized to fit the number of demos:
%   - the title (title only: the instructions are at the bottom);
%   - one row per demo, "Demo <n>: <title> (<about how long>)",
%     left-justified, with its mark at the left (a green check once shown,
%     a grey "?" before; a blinking green run arrow while it runs). A row
%     is a framed panel holding a text that takes clicks (a text control
%     with Enable 'inactive' runs its ButtonDownFcn on a left click), so
%     its words can be left-justified, which a pushbutton's cannot;
%   - a dark line, then the icon buttons: play all ("1 -> N"), start over
%     (the circle arrow), and Close at the bottom right;
%   - the status line in bold, then the instructions under it.
numDemos = size(demoList,1);
rowHeight = 34;
figureWidth = 620;
bottomHeight = 136;
figureHeight = 52 + rowHeight*numDemos + 10 + bottomHeight;
oldPosition = get(menuFigure, 'Position');
set(menuFigure, 'Position', [oldPosition(1) oldPosition(2)+oldPosition(4)-figureHeight figureWidth figureHeight], ...
    'Name', menuTitle, 'NumberTitle', 'off', 'MenuBar', 'none', 'ToolBar', 'none', 'Resize', 'off');
backgroundColor = get(menuFigure, 'Color');
buttonColor = [0.97 0.97 0.97];

uicontrol(menuFigure, 'Style', 'text', 'Units', 'pixels', 'Position', [15 figureHeight-42 figureWidth-30 28], ...
    'String', menuTitle, 'FontSize', 13, 'FontWeight', 'bold', 'HorizontalAlignment', 'left', ...
    'BackgroundColor', backgroundColor, 'Tag', 'demoMenu_title');

for ith_demo = 1:numDemos
    rowBottom = figureHeight - 52 - rowHeight*ith_demo;
    thisChoice = sprintf('%.0f', ith_demo);
    % The mark, at the row's left (a button that takes no clicks)
    uicontrol(menuFigure, 'Style', 'pushbutton', 'Units', 'pixels', 'Position', [15 rowBottom+4 24 24], ...
        'String', '', 'Enable', 'inactive', 'FontSize', 11, 'FontWeight', 'bold', ...
        'BackgroundColor', backgroundColor, 'Tag', sprintf('demoMenu_mark%.0f', ith_demo));
    % The row: a framed panel, and in it the demo's words, which take clicks
    rowFrame = uipanel(menuFigure, 'Units', 'pixels', 'Position', [48 rowBottom+1 figureWidth-63 rowHeight-4], ...
        'BorderType', 'line', 'BorderWidth', 1, 'HighlightColor', [0.53 0.53 0.53], ...
        'BackgroundColor', [1 1 1], 'Tag', sprintf('demoMenu_row%.0f', ith_demo));
    uicontrol(rowFrame, 'Style', 'text', 'Units', 'normalized', 'Position', [0.015 0.12 0.97 0.72], ...
        'String', sprintf('Demo %.0f: %s (%s)', ith_demo, demoList{ith_demo,2}, demoList{ith_demo,3}), ...
        'HorizontalAlignment', 'left', 'FontSize', 10, 'Enable', 'inactive', 'BackgroundColor', [1 1 1], ...
        'Tag', sprintf('demoMenu_demo%.0f', ith_demo), ...
        'TooltipString', sprintf('Runs %s (key %.0f)', demoList{ith_demo,1}, ith_demo), ...
        'ButtonDownFcn', @(textHandle, ~) fcn_INTERNAL_choose(ancestor(textHandle,'figure'), thisChoice));
end

% A dark line between the demos and the buttons
uipanel(menuFigure, 'Units', 'pixels', 'Position', [0 bottomHeight figureWidth 2], 'BorderType', 'none', ...
    'BackgroundColor', [0.37 0.37 0.37], 'Tag', 'demoMenu_separator');

% The icon buttons: play all shows "1 -> N" beside its triangle (always
% the whole range, Q053 A; it skips demos already shown, as its hover
% words say); start over is the circle arrow; Close sits at the bottom
% right corner
uicontrol(menuFigure, 'Style', 'pushbutton', 'Units', 'pixels', 'Position', [15 88 110 36], ...
    'String', sprintf('%s  1 %s %.0f', char(9654), char(8594), numDemos), 'FontSize', 12, 'FontWeight', 'bold', ...
    'BackgroundColor', buttonColor, 'Tag', 'demoMenu_playAll', ...
    'TooltipString', sprintf('Play demos 1 to %.0f in order, skipping those already shown (key a)', numDemos), ...
    'Callback', @(buttonHandle, ~) fcn_INTERNAL_choose(ancestor(buttonHandle,'figure'), 'a'));
uicontrol(menuFigure, 'Style', 'pushbutton', 'Units', 'pixels', 'Position', [135 88 42 36], ...
    'String', '', 'CData', fcn_BoundedAStar_demoIcon('startOver', SizePixels=22, BackgroundColor=buttonColor), ...
    'UserData', 'startOver', 'BackgroundColor', buttonColor, 'Tag', 'demoMenu_startOver', ...
    'TooltipString', 'Start over: clear the checks (key s)', ...
    'Callback', @(buttonHandle, ~) fcn_INTERNAL_choose(ancestor(buttonHandle,'figure'), 's'));
uicontrol(menuFigure, 'Style', 'pushbutton', 'Units', 'pixels', 'Position', [figureWidth-56 10 44 40], ...
    'String', '', 'CData', fcn_BoundedAStar_demoIcon('close', SizePixels=22, BackgroundColor=buttonColor), ...
    'UserData', 'close', 'BackgroundColor', buttonColor, 'Tag', 'demoMenu_close', ...
    'TooltipString', 'Close the menu (q or Escape)', ...
    'Callback', @(buttonHandle, ~) fcn_INTERNAL_choose(ancestor(buttonHandle,'figure'), 'q'));

% The status (bold), then the instructions on their own lines below it
uicontrol(menuFigure, 'Style', 'text', 'Units', 'pixels', 'Position', [15 56 figureWidth-80 20], ...
    'String', '', 'FontSize', 10, 'FontWeight', 'bold', 'HorizontalAlignment', 'left', ...
    'BackgroundColor', backgroundColor, 'Tag', 'demoMenu_status');
uicontrol(menuFigure, 'Style', 'text', 'Units', 'pixels', 'Position', [15 10 figureWidth-80 40], ...
    'String', '', 'FontSize', 9, 'HorizontalAlignment', 'left', ...
    'BackgroundColor', backgroundColor, 'Tag', 'demoMenu_help');

% The marks' icons, drawn once
markIcons.check = fcn_BoundedAStar_demoIcon('check', SizePixels=20, Color=[0.23 0.43 0.07], BackgroundColor=backgroundColor);
markIcons.run = fcn_BoundedAStar_demoIcon('run', SizePixels=20, Color=[0.23 0.43 0.07], BackgroundColor=backgroundColor);
markIcons.blank = fcn_BoundedAStar_demoIcon('blank', SizePixels=20, BackgroundColor=backgroundColor);
setappdata(menuFigure, 'demoMenuMarkIcons', markIcons);
end % Ends fcn_INTERNAL_makeControls

%% fcn_INTERNAL_choose
function fcn_INTERNAL_choose(menuFigure, thisChoice)
% A button (or its key) only records the choice and wakes the menu's
% loop, which runs it; nothing slow happens inside the callback
if ~ishghandle(menuFigure)
    return
end
state = getappdata(menuFigure, 'demoMenuState');
if strcmp(thisChoice, 'q') && state.Running > 0
    % Close while a demo runs: end that demo and any Play all, then close
    % the menu (bug B005)
    fcn_INTERNAL_requestQuit(menuFigure);
    return
end
state.Choice = thisChoice;
setappdata(menuFigure, 'demoMenuState', state);
uiresume(menuFigure);
end % Ends fcn_INTERNAL_choose

%% fcn_INTERNAL_requestQuit
function fcn_INTERNAL_requestQuit(menuFigure)
% Marks that the reader asked to stop, and closes the running demo's
% figure (a panel demo's figure carries its script name as its Tag), so
% the demo returns at once; the menu's loops see the mark, run no further
% demo, and close the menu (bug B005)
state = getappdata(menuFigure, 'demoMenuState');
state.QuitRequested = true;
setappdata(menuFigure, 'demoMenuState', state);
if state.Running > 0
    demoFigures = findall(groot, 'Type', 'figure', 'Tag', state.DemoList{state.Running,1});
    delete(demoFigures);
end
uiresume(menuFigure);
end % Ends fcn_INTERNAL_requestQuit

%% fcn_INTERNAL_closeRequest
function fcn_INTERNAL_closeRequest(menuFigure)
% The menu window's own x: ends a running demo (and Play all) first, so no
% demo window is left behind, then closes the menu (bug B005)
state = getappdata(menuFigure, 'demoMenuState');
if ~isempty(state) && state.Running > 0
    fcn_INTERNAL_requestQuit(menuFigure);
end
delete(menuFigure);
end % Ends fcn_INTERNAL_closeRequest

%% fcn_INTERNAL_removeGrootData
function fcn_INTERNAL_removeGrootData(dataName)
% Removes a value this menu left on groot for the demos it runs
if isappdata(groot, dataName)
    rmappdata(groot, dataName);
end
end % Ends fcn_INTERNAL_removeGrootData

%% fcn_INTERNAL_keyPressed
function fcn_INTERNAL_keyPressed(menuFigure, keyEvent)
% The keyboard: a demo's number runs it (demos 1 to 9), Enter runs the
% next demo not yet shown, a plays all, s starts over, q or Escape closes
try
    typedCharacter = keyEvent.Character;
catch
    typedCharacter = ''; % a key event made by a test may have no Character
end
state = getappdata(menuFigure, 'demoMenuState');
if ~isempty(typedCharacter) && any(typedCharacter == '123456789') && str2double(typedCharacter) <= size(state.DemoList,1)
    fcn_INTERNAL_choose(menuFigure, typedCharacter);
    return
end
switch keyEvent.Key
    case 'return'
        fcn_INTERNAL_choose(menuFigure, 'enter');
    case 'a'
        fcn_INTERNAL_choose(menuFigure, 'a');
    case 's'
        fcn_INTERNAL_choose(menuFigure, 's');
    case {'q','escape'}
        fcn_INTERNAL_choose(menuFigure, 'q');
end
end % Ends fcn_INTERNAL_keyPressed

%% fcn_INTERNAL_doChoice
function [demosRun, flagQuit] = fcn_INTERNAL_doChoice(menuFigure, thisChoice, demosRun)
% Does one choice: a demo's number, '' or 'enter' (the next demo not yet
% shown; once all are shown, close), 'a' (play all not yet shown), 's'
% (start over) or 'q' (close)
flagQuit = false;
state = getappdata(menuFigure, 'demoMenuState');
numDemos = size(state.DemoList,1);
switch thisChoice
    case {'', 'enter'}
        nextDemo = find(~state.Shown, 1, 'first');
        if isempty(nextDemo)
            flagQuit = true;
        else
            demosRun = fcn_INTERNAL_runDemo(menuFigure, nextDemo, demosRun);
        end
    case 'a'
        for ith_demo = reshape(find(~state.Shown), 1, [])
            if ~ishghandle(menuFigure) || fcn_INTERNAL_quitRequested(menuFigure)
                break
            end
            demosRun = fcn_INTERNAL_runDemo(menuFigure, ith_demo, demosRun);
        end
    case 's'
        state.Shown(:) = false;
        setappdata(menuFigure, 'demoMenuState', state);
        fcn_INTERNAL_saveMemory(state);
        fcn_INTERNAL_render(menuFigure);
    case 'q'
        flagQuit = true;
    otherwise
        demoNumber = str2double(thisChoice);
        if ~isnan(demoNumber) && demoNumber==round(demoNumber) && demoNumber>=1 && demoNumber<=numDemos
            demosRun = fcn_INTERNAL_runDemo(menuFigure, demoNumber, demosRun);
        else
            error('BoundedAStar:demoMenu:badChoice','"%s" is not a choice of this menu: a demo''s number, '''' (Enter), a, s or q.', thisChoice);
        end
end
% Close pressed while a demo ran: the menu closes now (bug B005)
if ishghandle(menuFigure) && fcn_INTERNAL_quitRequested(menuFigure)
    flagQuit = true;
end
end % Ends fcn_INTERNAL_doChoice

%% fcn_INTERNAL_quitRequested
function flagQuitRequested = fcn_INTERNAL_quitRequested(menuFigure)
% True once Close was pressed while a demo ran (bug B005)
state = getappdata(menuFigure, 'demoMenuState');
flagQuitRequested = state.QuitRequested;
end % Ends fcn_INTERNAL_quitRequested

%% fcn_INTERNAL_runDemo
function demosRun = fcn_INTERNAL_runDemo(menuFigure, demoNumber, demosRun)
% Runs one demo in the base workspace, with the menu's buttons switched
% off meanwhile; marks it shown, and prints the one command that runs it
% outside the menu. An error in the demo is printed, and the menu goes on.
state = getappdata(menuFigure, 'demoMenuState');
scriptName = state.DemoList{demoNumber,1};
state.Running = demoNumber;
setappdata(menuFigure, 'demoMenuState', state);
fcn_INTERNAL_render(menuFigure); % rows and buttons inactive, the run arrow on this demo

% The run arrow blinks, once a second, while the demo runs (a timer; it
% is stopped and deleted however the demo ends)
markHandle = findobj(menuFigure, 'Tag', sprintf('demoMenu_mark%.0f', demoNumber));
blinkTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.5, 'Name', 'demoMenu_blink', ...
    'TimerFcn', @(~, ~) fcn_INTERNAL_blink(markHandle, getappdata(menuFigure, 'demoMenuMarkIcons')));
stopBlinking = onCleanup(@() fcn_INTERNAL_stopTimer(blinkTimer));
start(blinkTimer);
drawnow;

% The demo names its figure "Demo <n>: ..." from demoMenuChoice, and
% clears it
assignin('base', 'demoMenuChoice', sprintf('%.0f', demoNumber));
try
    evalin('base', scriptName);
catch demoError
    fprintf(1, 'Demo %.0f (%s) stopped with an error:\n%s\n', demoNumber, scriptName, demoError.message);
end
clear stopBlinking % stops and deletes the timer now
demosRun{end+1} = scriptName;
fprintf(1, ' \nThe previous demonstration can be run outside the menu via the following command:\n    %s\n \n', scriptName);

if ishghandle(menuFigure)
    state = getappdata(menuFigure, 'demoMenuState');
    state.Shown(demoNumber) = true;
    state.Running = 0;
    setappdata(menuFigure, 'demoMenuState', state);
    fcn_INTERNAL_saveMemory(state);
    fcn_INTERNAL_render(menuFigure);
end
end % Ends fcn_INTERNAL_runDemo

%% fcn_INTERNAL_saveMemory
function fcn_INTERNAL_saveMemory(state)
% Keeps the shown marks in the memory file, by script name, so a demo
% added to the list later starts unshown
if isempty(state.MemoryFile)
    return
end
shownScripts = state.DemoList(state.Shown,1);
save(state.MemoryFile, 'shownScripts');
end % Ends fcn_INTERNAL_saveMemory

%% fcn_INTERNAL_render
function fcn_INTERNAL_render(menuFigure)
% Draws each row and mark as layout M2 says (D028), then the status and
% instructions:
%   - done: dark grey row, no bold outline, a green check;
%   - the demo running, or (when none runs) the next demo not yet shown:
%     a bold blue outline and bold words; the running one has the run
%     arrow, the next one a grey "?";
%   - not yet shown: a white row and a grey "?";
%   - while a demo runs, every other row and button is inactive and pale.
% Each mark's UserData says which it shows: 'done', 'notYet' or 'running'.
state = getappdata(menuFigure, 'demoMenuState');
markIcons = getappdata(menuFigure, 'demoMenuMarkIcons');
numDemos = size(state.DemoList,1);
flagRunning = state.Running > 0;
nextDemo = find(~state.Shown, 1, 'first');
if flagRunning
    outlinedDemo = state.Running;
else
    outlinedDemo = nextDemo;
end
doneColor = [0.70 0.70 0.70];
paleColor = [0.90 0.90 0.90];
for ith_demo = 1:numDemos
    rowFrame = findobj(menuFigure, 'Tag', sprintf('demoMenu_row%.0f', ith_demo));
    rowText = findobj(menuFigure, 'Tag', sprintf('demoMenu_demo%.0f', ith_demo));
    markHandle = findobj(menuFigure, 'Tag', sprintf('demoMenu_mark%.0f', ith_demo));
    flagOutlined = isequal(ith_demo, outlinedDemo);
    % The row's colour and outline
    if flagOutlined
        rowColor = [1 1 1];
        set(rowFrame, 'BorderWidth', 3, 'HighlightColor', [0.05 0.27 0.49]);
        set(rowText, 'FontWeight', 'bold', 'ForegroundColor', [0 0 0]);
    else
        if state.Shown(ith_demo)
            rowColor = doneColor;
        elseif flagRunning
            rowColor = paleColor;
        else
            rowColor = [1 1 1];
        end
        set(rowFrame, 'BorderWidth', 1, 'HighlightColor', [0.53 0.53 0.53]);
        if flagRunning && ~state.Shown(ith_demo)
            set(rowText, 'FontWeight', 'normal', 'ForegroundColor', [0.5 0.5 0.5]);
        else
            set(rowText, 'FontWeight', 'normal', 'ForegroundColor', [0 0 0]);
        end
    end
    set(rowFrame, 'BackgroundColor', rowColor);
    set(rowText, 'BackgroundColor', rowColor);
    % Rows take clicks only while no demo runs
    if flagRunning
        set(rowText, 'ButtonDownFcn', '');
    else
        thisChoice = sprintf('%.0f', ith_demo);
        set(rowText, 'ButtonDownFcn', @(textHandle, ~) fcn_INTERNAL_choose(ancestor(textHandle,'figure'), thisChoice));
    end
    % The mark
    if flagRunning && ith_demo==state.Running
        set(markHandle, 'CData', markIcons.run, 'String', '', 'UserData', 'running', 'TooltipString', 'Running now');
    elseif state.Shown(ith_demo)
        set(markHandle, 'CData', markIcons.check, 'String', '', 'UserData', 'done', 'TooltipString', 'Shown');
    else
        set(markHandle, 'CData', [], 'String', '?', 'ForegroundColor', [0.53 0.53 0.53], 'UserData', 'notYet', 'TooltipString', 'Not shown yet');
    end
end

% The buttons: Play all and Start over are inactive while a demo runs;
% Close always works, and while a demo runs it stops it (bug B005)
if flagRunning
    set(findobj(menuFigure, '-regexp', 'Tag', '^demoMenu_(playAll|startOver)$'), 'Enable', 'off');
else
    set(findobj(menuFigure, '-regexp', 'Tag', '^demoMenu_(playAll|startOver)$'), 'Enable', 'on');
end
set(findobj(menuFigure, 'Tag', 'demoMenu_close'), 'Enable', 'on');

% The status (bold), then the instructions on their own lines
shownNumbers = find(state.Shown);
if flagRunning
    statusLine = sprintf('Status: running demo %.0f.', state.Running);
    helpLines = ['The cross in the demo window (or q there) ends this demo. The cross here (or q here) stops ' ...
        'every demo and closes this menu.'];
elseif isempty(shownNumbers)
    statusLine = sprintf('Status: no demo shown yet; next is demo %.0f.', nextDemo);
    helpLines = 'Click a demo, or type its number. Enter runs the next one; a plays all not yet shown; s starts over; q closes.';
elseif isempty(nextDemo)
    statusLine = 'Status: every demo has been shown.';
    helpLines = 'Click a demo to see it again, or type its number. s starts over; Enter or q closes.';
else
    statusLine = sprintf('Status: %s shown; next is demo %.0f.', fcn_INTERNAL_listDemos(shownNumbers), nextDemo);
    helpLines = 'Click a demo, or type its number. Enter runs the next one; a plays all not yet shown; s starts over; q closes.';
end
set(findobj(menuFigure, 'Tag', 'demoMenu_status'), 'String', statusLine);
set(findobj(menuFigure, 'Tag', 'demoMenu_help'), 'String', helpLines);
drawnow;
end % Ends fcn_INTERNAL_render

%% fcn_INTERNAL_listDemos
function listText = fcn_INTERNAL_listDemos(demoNumbers)
% "demo 2", "demos 1 and 2", "demos 1, 2 and 4"
numberTexts = arrayfun(@(demoNumber) sprintf('%.0f', demoNumber), demoNumbers(:)', 'UniformOutput', false);
if isscalar(numberTexts)
    listText = ['demo ' numberTexts{1}];
else
    listText = ['demos ' strjoin(numberTexts(1:end-1), ', ') ' and ' numberTexts{end}];
end
end % Ends fcn_INTERNAL_listDemos

%% fcn_INTERNAL_blink
function fcn_INTERNAL_blink(markHandle, markIcons)
% Swaps the run arrow and a blank, so the arrow blinks
if ~ishghandle(markHandle)
    return
end
if isequal(get(markHandle, 'CData'), markIcons.run)
    set(markHandle, 'CData', markIcons.blank);
else
    set(markHandle, 'CData', markIcons.run);
end
end % Ends fcn_INTERNAL_blink

%% fcn_INTERNAL_removeSessionSpeed
function fcn_INTERNAL_removeSessionSpeed()
% Ends the menu session's playing speed, so a demo run on its own later
% starts at 1.0x
if isappdata(groot, 'demoPanelsSessionSpeed')
    rmappdata(groot, 'demoPanelsSessionSpeed');
end
end % Ends fcn_INTERNAL_removeSessionSpeed

%% fcn_INTERNAL_stopTimer
function fcn_INTERNAL_stopTimer(thisTimer)
% Stops and deletes a timer, if it is still there
if isvalid(thisTimer)
    stop(thisTimer);
    delete(thisTimer);
end
end % Ends fcn_INTERNAL_stopTimer
