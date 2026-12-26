function demoFigure = fcn_BoundedAStar_demoPanels(panels, options)
% fcn_BoundedAStar_demoPanels
% Shows a demo as a list of panels in one figure, with buttons along the
% bottom to go back and forward through them. A panel is one step of the
% demo's story (the goal, the setup, step 1, ...); it may have several
% steps of its own (the frames of an animation). Each panel is drawn from
% scratch by its own drawing function, so any panel, at any step, can be
% shown again. Two lines of text across the top of the figure give the
% demo's goal with "Panel 3 of 9, step 7 of 52" (bold), then the panel's
% narration (wrapped to the figure's width), so a screenshot, or a
% sentence in an explanation file, can name the exact place.
%
% Every demo in a repo's DemoScripts folder plays through this function,
% so all demos look and work the same. Another repo copies it renamed
% fcn_<Repo>_demoPanels, with its error IDs and debug flags renamed too,
% so copies in two repos never shadow each other on the path.
%
% The demo starts playing: it moves on by itself, showing each step for
% the time the panel asks for. The controls sit in a shaded strip along
% the bottom, under a dark line, so the plot never meets them (layout L3):
%   - a status line (panel, step, playing or paused);
%   - a progress bar: a dot per step, a tick between panels, darker up to
%     the current step, a clear box on it; a click jumps to that step;
%   - centered under the plot, back one step, Play / Pause (framed, the
%     main button), forward one step, with back one panel and forward one
%     panel set apart on either side;
%   - under Play, small slower and faster buttons beside the speed (1.0x);
%   - Close, always at the bottom right.
% The buttons show standard media icons; hovering over one shows its
% words. Any click on a step or panel button pauses the playing; Play
% goes on from where the reader is. Slower and faster change the playing
% speed (0.25x to 4x) without pausing. Close (or the q or Escape
% key) closes the figure and ends the demo. The keyboard does the rest
% too: left and right arrows step, up and down arrows (or page up and
% page down) change panel, the space bar plays or pauses, minus and plus
% play slower and faster. At the end it waits until the figure is closed.
%
% In a hidden run (MATLAB started with -batch, or a hidden figure) it
% plays every panel through once, leaves the figure open, and returns.
%
% FORMAT:
%
%       demoFigure = fcn_BoundedAStar_demoPanels(panels, ...
%           (Goal=goal), (FigureTag=figureTag), (StartPanel=startPanel), ...
%           (AutoPlay=autoPlay), (PlaySpeed=playSpeed), (WaitAtEnd=waitAtEnd), ...
%           (FigNum=figNum))
%
%      Optional inputs are given as Name=Value pairs after the required
%      input, in any order. Any option not given takes its default.
%
% INPUTS:
%
%      panels: a structure array, one element per panel, in order, with the
%      fields
%         Lines    - the panel's narration: a cell array of lines of text,
%                    shown at the top of the figure under the goal
%         Nsteps   - how many steps the panel has: 1 for a still picture,
%                    one per frame for an animation
%         Seconds  - how long each step is shown while playing: one number
%                    for every step, or one per step (Nsteps of them)
%         DrawFcn  - a function handle, called as
%                       stepLines = DrawFcn(axesHandle, stepIndex)
%                    It draws the panel at that step into axesHandle,
%                    which is as new: empty, with MATLAB's default look
%                    (limits, scales, ticks, labels, colours, no title, no
%                    legend, no colour bar) and "hold on". So nothing
%                    another step set is left over, and each step sets the
%                    limits, labels and, if it wants one, the title it
%                    needs. Its plot box is centered and held in
%                    place: a legend it makes, legend(axesHandle), is moved
%                    to a band under the plot, centered, in as few rows as
%                    fit (with smaller text when there are many entries),
%                    so the plot never moves when it appears. It returns a
%                    cell array of extra narration lines for that step
%                    ({} for none), for example {'Now at cut 0.50 m'},
%                    shown under the panel's Lines.
%                    A step that needs several plots side by side (tiles)
%                    may hide axesHandle and make its own axes in the
%                    figure, ancestor(axesHandle,'figure'), each with the
%                    Tag 'demoPanels_tile'. A tile may be map axes
%                    (geoaxes). Before the next step is drawn,
%                    every axes or geoaxes with that Tag is deleted and axesHandle is
%                    shown again. Put each tile on "hold on" before
%                    plotting into it: a plot into axes without hold
%                    resets them, Tag included, and the tile then stays.
%                    A tile tagged 'demoPanels_panelTile' instead is kept
%                    between the steps of one panel, and deleted only
%                    when the panel changes: an animation can make a
%                    costly map once and redraw only what moves in it.
%         Marks    - (optional field) the steps of this panel worth jumping
%                    to, as step numbers (for example the frames of a
%                    continuous animation where something changes). Each
%                    shows on the progress bar as a blue tick with a small
%                    triangle above it, and a click within 8 pixels of one
%                    lands exactly on it. [] or a missing field for none.
%                    A panel whose steps sit closer than 5 pixels apart on
%                    the bar shows no dot per step, so a long animation's
%                    bar reads as one smooth bar.
%                    While playing, the time spent drawing a step counts
%                    toward its Seconds. For a smooth animation keep each
%                    frame quick: a legend costs about 60 ms to build
%                    (measured, hidden), so an animation's frames are
%                    best drawn without one (label things in the plot,
%                    and give the legend in a still panel before it).
%         FrameFcn - (optional field) frames by the clock, for a smooth
%                    animation at every speed. A function handle, called
%                    as
%                       frameLines = FrameFcn(axesHandle, stepIndex, fraction)
%                    only while playing, again and again between one
%                    step and the next, as fast as it draws. fraction
%                    (above 0, below 1) is how far the clock has gone
%                    through the step's Seconds at the playing speed, so
%                    an animation shows the moment between step k and
%                    step k+1 that the clock has reached (for a replay:
%                    time(k) + fraction*(time(k+1)-time(k))). The step's
%                    own picture (fraction 0) is still drawn by DrawFcn,
%                    which is all a paused or stepped reader sees. It
%                    must only move what moves (the axes are not cleared
%                    between frames): use panel tiles. It returns {} or
%                    new narration lines for the moment shown. Without
%                    it, a step is one still picture shown for Seconds,
%                    so a slow speed shows the same jumps, only longer
%                    apart (PlotRoad T008, Sean's Q082 A).
%         AnimationControls - (optional field) true to show three small
%                    zoom controls at the plot's top right corner while
%                    this panel is shown: zoom out, the zoom (1.0x), zoom
%                    in. MATLAB's own toolbar for the plot is hidden there.
%                    The zoom is kept from frame to frame, around whatever
%                    limits each frame sets, and so is a zoom or pan the
%                    reader makes with the mouse; it goes back to 1.0x on
%                    the next panel. It works on axesHandle only (not on
%                    tiles), with plain number axes. Default is false, as
%                    most demos have no animation.
%                    A panel can also have controls of its own (check boxes
%                    or buttons, best placed inside the plot along its
%                    bottom): make each a uicontrol of the figure with the
%                    Tag 'demoPanels_panelControl', once (look for it
%                    first with findobj). They stay while the panel stays
%                    and are deleted when it changes. To draw the step
%                    again after one is used, its Callback calls
%                       redrawStep = getappdata(gcbf, 'demoPanelsRedraw');
%                       redrawStep();
%
%     (OPTIONAL INPUTS, given as Name=Value pairs)
%
%      Goal: the demo's goal, the first (bold) line at the top of the
%      figure, before the panel and step count. Default is '' (the count
%      only).
%
%      FigureTag: the Tag of the demo's figure. If a figure with this Tag
%      is open, it is reused (cleared); otherwise a new one is made.
%      Default is 'fcn_BoundedAStar_demoPanels'.
%
%      StartPanel: the panel to open at. Default is 1. (A demo script
%      passes on a variable demoStartPanel the reader has set, so that an
%      explanation file can say "run with demoStartPanel = 4".)
%
%      AutoPlay: true to start playing, false to open paused at the first
%      step of StartPanel. Default is true.
%
%      PlaySpeed: how much faster than the panels' Seconds to play: 2
%      halves every pause, 1000 plays with almost no pause (for tests).
%      Default is 1. The slower and faster buttons move it along the
%      ladder 0.25, 0.33, 0.5, 0.67, 1, 1.5, 2, 3, 4. While a demo menu
%      (fcn_BoundedAStar_demoMenu) is open, a demo left at the default starts
%      at the speed last set in that menu session, and its speed changes
%      carry to the next demo run from the menu.
%
%      WaitAtEnd: true to wait, after playing, until the reader closes the
%      figure (the reader can still step back and forward meanwhile);
%      false to return once playing stops. In a hidden run it never waits.
%      Default is true.
%
%      FigNum: a figure number to use instead of the figure found by
%      FigureTag. Default is [] (use FigureTag). If set to -1, skips any
%      input checking or debugging (the panels are still shown, which is
%      what this function is for).
%
% OUTPUTS:
%
%      demoFigure: the handle of the demo's figure (deleted if the reader
%      closed it). While it is open, its application data
%      'demoPanelsState' holds the panel and step shown (fields Panel,
%      Step, IsPlaying, PlaySpeed); the buttons have the Tags
%      'demoPanels_previousPanel', 'demoPanels_previousStep',
%      'demoPanels_slower', 'demoPanels_play', 'demoPanels_faster',
%      'demoPanels_nextStep', 'demoPanels_nextPanel', 'demoPanels_close'
%      (Play and Pause are two stacked buttons, one shown at a time:
%      'demoPanels_play' is the one shown, 'demoPanels_playHidden' the
%      other),
%      the speed between slower and faster the Tag 'demoPanels_speed',
%      the status line the Tag 'demoPanels_label', the progress bar (an
%      axes with HandleVisibility 'off', found with findall) the Tag
%      'demoPanels_progress', and its marker box the Tag
%      'demoPanels_progressMarker'; each icon button's UserData names its
%      icon (Play's is 'play' or 'pause'),
%      and the two text boxes at the top (annotations, found with
%      findall) the Tags 'demoPanels_goal' and 'demoPanels_narration', so
%      a test can press the buttons and read the result. The zoom controls
%      (AnimationControls) have the Tags 'demoPanels_zoomOut',
%      'demoPanels_zoomShown' and 'demoPanels_zoomIn'; they are made only
%      if a panel asks for them. The application data 'demoPanelsRedraw' is
%      a function that draws the step shown again.
%
% DEPENDENCIES:
%
%      fcn_BoundedAStar_demoIcon (this repo; nothing outside base MATLAB)
%
% EXAMPLES:
%
%       % A one-panel demo: a square that shrinks in 10 steps, half a
%       % second each. drawSquare is your own function: drawSquare(ax, k)
%       % draws the square at step k into the axes ax and returns {}.
%       panels.Lines = {'A square shrinking'};
%       panels.Nsteps = 10;
%       panels.Seconds = 0.5;
%       panels.DrawFcn = @(ax, k) drawSquare(ax, k);
%       fcn_BoundedAStar_demoPanels(panels, Goal='Demo: a square');
%
%       See the script:
%       script_test_fcn_BoundedAStar_demoPanels for a full test suite, and
%       the demos in DemoScripts (script_demo_BoundedAStar_measurePath, for
%       example).
%
% This function was written on 2026_12_14 by S. Brennan
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
%
% 2026_12_14 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code in VertexSkeleton, as its demoPanels function: back and
%   % forward buttons, play and pause, a panel and step count, slower and
%   % faster buttons, and tiles (VertexSkeleton W024, W025)
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - copied into Templates as fcn_BoundedAStar_demoPanels, so every IVSG
%   % repo's demos can use it (VertexSkeleton's request W026; Templates
%   % W034, D023)
% - a Close button, and the q and Escape keys, close the figure and end
%   % the demo (Templates Q031)
% - the label says only "(playing)" or "(paused)", to leave room for the
%   % Close button
% - Play / Pause, the main button, sits in a frame with a thick dark-blue
%   % border, is slightly taller, and has bold text (Sean, T003, 01:20:
%   % "This is the main button in the demo, but that is not clear")
% - The buttons show standard media symbols, in the order Sean set (back
%   % one panel, back one step, Play / Pause, forward one step, forward
%   % one panel, slower, the speed, faster, Close), with their words in
%   % the hover text, for readers whose first language is not English
%   % (Sean, T003, 01:27). The speed shows between slower and faster
%   % ("1.0x"), no longer in the label. The step buttons' symbols are
%   % plainly smaller than the panel buttons' (9 and 16 point; Sean,
%   % T003, 01:30).
% - Layout L3 (D027, Sean's mockup review 01:46-02:10): a shaded control
%   % strip under a dark line, laid out in pixels and kept in place when
%   % the figure is resized; a status line; a progress bar that a click
%   % jumps along; the step and play trio centered under the plot, the
%   % panel buttons set apart; the speed row under Play; Close at the
%   % bottom right. Icons are drawn by fcn_BoundedAStar_demoIcon, not taken
%   % from a font. A new figure opens 760 x 720 pixels.
% - The strip is 170 pixels tall (was 150, which put the progress bar on
%   % Play's frame; Sean, T003, 03:58)
% - The playing speed carries from one demo to the next run from the same
%   % demo menu, through the menu session's speed on groot (Sean, Q056 A)
% - The plot box is centered and held fixed (PositionConstraint
%   % 'innerposition'), and a demo's legend is placed in a band under the
%   % plot, horizontal and centered, in as few rows as fit (Location
%   % 'none', so MATLAB does not move the plot): the plot no longer jumps
%   % when the first legend appears, and stays centered (Sean, T003, 04:39;
%   % Q057 A)
% - An optional Marks field per panel: steps worth jumping to, shown as
%   % blue ticks on the progress bar; a click near one lands on it. The
%   % per-step dots are left out when closer than 5 pixels apart, so a
%   % continuous animation's bar is one smooth bar (Sean, 2026-12-16
%   % 12:38, the continuous-animation example; Templates W041)
% - While playing, the time spent drawing a step counts toward its
%   % Seconds, so an animation keeps its pace as long as drawing is
%   % quicker than Seconds (W041)
%
% 2026_12_17 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% (The entries of 2026_12_17 to 2026_12_19 were made and tested in
% PlotRoad's copy of this function, and brought back here on 2026_12_22.)
% - tiles may also be map axes (geoaxes): before each step, every axes
%   % or geoaxes with the Tag 'demoPanels_tile' is deleted, so PlotRoad's
%   % latitude-longitude panels leave no old map behind (PlotRoad Q033 A;
%   % sent to Templates as a change request)
% - Run from a demo menu (fcn_BoundedAStar_demoMenu), the figure opens beside
%   % the menu, not over it, so the menu's Close stays in reach (PlotRoad
%   % bug B005; Sean, 2026-12-17 04:08: "it allows each demo figure to be
%   % plotted on top of the main demo panel")
% - Panel tiles: axes or geoaxes tagged 'demoPanels_panelTile' are kept
%   % between the steps of one panel and deleted when the panel changes,
%   % so an animation can make a map once and redraw only what moves
%   % (PlotRoad bug B007: demo 7's replay made a new satellite map for
%   % every frame and froze MATLAB on screen; Sean's Q047 C)
% - The Play button's icon is changed only when it must change, and the
%   % button is then redrawn at once (PlotRoad bug B006, a blank white Play
%   % button after a click; the cause is a guess, not yet confirmed)
%
% 2026_12_18 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - While the play loop runs, buttons and keys only ask for a redraw; the
%   % loop draws, so no drawing (and no change of the Play button's
%   % picture) happens inside a button's own callback, and a click during
%   % a drawing is queued, never started on top of it. The loop waits in
%   % short slices, so a click is drawn at once (PlotRoad card #2, bugs
%   % B006 and B007, Sean's Q065 A; both still to be confirmed on screen)
%
% 2026_12_19 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Play and Pause are two stacked buttons, one shown at a time; the Tag
%   % 'demoPanels_play' names the one shown. Before, one button's
%   % picture was changed, which on screen left it blank white for about
%   % half a second after demo 7 had run (PlotRoad bug B006: reproduced
%   % by Claude's on-screen runs 2026-12-19, and gone in a run where the
%   % picture was never changed; Sean's Q075 A)
% - An optional FrameFcn field per panel: while playing, the loop draws
%   % frames by the clock between one step and the next, as fast as they
%   % draw, so an animation is smooth at every speed. Before, a step was
%   % one still picture, and 0.25x showed the same jumps four times as
%   % far apart (PlotRoad T008, Sean, 2026-12-19 22:54: "a 2 out of 10";
%   % Q082 A, D042). The state counts the frames drawn (FrameCount).
%
% 2026_12_22 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - brought PlotRoad's changes above back into Templates (Templates W043;
%   % PlotRoad's requests W024, W026, W027, W032, W035)
% - Every step starts with the plot as new: before, limits, scales, ticks,
%   % labels and colours set by another step were left over, so a demo had
%   % to undo them itself (VDClass's request W112; Templates W044)
% - A step may give the plot a title of its own (it was erased)
% - A legend with many entries gets smaller text, down to 6 points, so 4
%   % or more rows no longer reach the x label
% - The narration and progress bar are changed only where they differ, not
%   % made again at each step, so a step takes less time
% - An optional AnimationControls field per panel: zoom controls on the
%   % plot, off by default, that keep the zoom from frame to frame; room
%   % for a panel's own controls ('demoPanels_panelControl'); and a public
%   % way to draw the step again ('demoPanelsRedraw') (Templates W045)
% - Closing the figure while a step is being drawn ends the demo quietly,
%   % where the drawing would have stopped with an error
%
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - A color bar no longer makes the plot narrower at every step: each step
%   % starts from the plot box the layout set, not from the axes as the last
%   % step left them (PlotRoad's request W040; Templates W051)
% - Resizing the figure while a color bar is shown keeps room for the bar:
%   % the step is drawn again (before, the bar's label was cut off)
% - In a figure less than 720 pixels tall, the plot box ends a little lower,
%   % so a step's own title no longer reaches into the narration (Dijkstra's
%   % request W008; Templates W055, Sean's Q083 A)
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
    panels
    options.Goal = ''                             % First title line: the demo's goal
    options.FigureTag = 'fcn_BoundedAStar_demoPanels' % Tag of the demo's figure
    options.StartPanel = 1                        % Panel to open at
    options.AutoPlay = true                       % Start playing
    options.PlaySpeed = 1                         % How much faster than Seconds to play
    options.WaitAtEnd = true                      % Wait for the reader to close the figure
    options.FigNum = []                           % Figure to use; [] by tag, -1 for fast mode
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

        % Check the panels: a non-empty structure array with the four fields
        if ~isstruct(panels) || isempty(panels) || ~all(isfield(panels,{'Lines','Nsteps','Seconds','DrawFcn'}))
            error('BoundedAStar:demoPanels:badPanels','panels must be a structure array with the fields Lines, Nsteps, Seconds and DrawFcn.');
        end
        for ith_panel = 1:numel(panels)
            thisPanel = panels(ith_panel);
            if ~iscell(thisPanel.Lines)
                error('BoundedAStar:demoPanels:badPanels','panels(%.0f).Lines must be a cell array of lines of text.', ith_panel);
            end
            if ~isnumeric(thisPanel.Nsteps) || ~isscalar(thisPanel.Nsteps) || thisPanel.Nsteps<1 || thisPanel.Nsteps~=round(thisPanel.Nsteps)
                error('BoundedAStar:demoPanels:badPanels','panels(%.0f).Nsteps must be a whole number, 1 or more.', ith_panel);
            end
            if ~isnumeric(thisPanel.Seconds) || any(thisPanel.Seconds<0) || ~(isscalar(thisPanel.Seconds) || numel(thisPanel.Seconds)==thisPanel.Nsteps)
                error('BoundedAStar:demoPanels:badPanels','panels(%.0f).Seconds must be one number, 0 or more, or one per step.', ith_panel);
            end
            if ~isa(thisPanel.DrawFcn,'function_handle')
                error('BoundedAStar:demoPanels:badPanels','panels(%.0f).DrawFcn must be a function handle.', ith_panel);
            end
            if isfield(thisPanel,'Marks') && ~isempty(thisPanel.Marks)
                if ~isnumeric(thisPanel.Marks) || any(thisPanel.Marks<1) || any(thisPanel.Marks>thisPanel.Nsteps) || any(thisPanel.Marks~=round(thisPanel.Marks))
                    error('BoundedAStar:demoPanels:badPanels','panels(%.0f).Marks must be step numbers from 1 to %.0f (its Nsteps).', ith_panel, thisPanel.Nsteps);
                end
            end
            if isfield(thisPanel,'FrameFcn') && ~isempty(thisPanel.FrameFcn) && ~isa(thisPanel.FrameFcn,'function_handle')
                error('BoundedAStar:demoPanels:badPanels','panels(%.0f).FrameFcn must be a function handle, or empty.', ith_panel);
            end
            if isfield(thisPanel,'AnimationControls') && ~isempty(thisPanel.AnimationControls) && ...
                    ~(isscalar(thisPanel.AnimationControls) && (islogical(thisPanel.AnimationControls) || isnumeric(thisPanel.AnimationControls)))
                error('BoundedAStar:demoPanels:badPanels','panels(%.0f).AnimationControls must be true or false, or empty.', ith_panel);
            end
        end

        % Check the options
        if ~(ischar(options.Goal) || isstring(options.Goal) || iscell(options.Goal))
            error('BoundedAStar:demoPanels:badOption','The Goal option must be text.');
        end
        if ~isnumeric(options.StartPanel) || ~isscalar(options.StartPanel) || options.StartPanel<1 || options.StartPanel>numel(panels) || options.StartPanel~=round(options.StartPanel)
            error('BoundedAStar:demoPanels:badOption','The StartPanel option must be a whole number from 1 to %.0f (the number of panels).', numel(panels));
        end
        if ~isnumeric(options.PlaySpeed) || ~isscalar(options.PlaySpeed) || options.PlaySpeed<=0
            error('BoundedAStar:demoPanels:badOption','The PlaySpeed option must be one number above 0.');
        end
        if ~isscalar(options.AutoPlay) || ~isscalar(options.WaitAtEnd)
            error('BoundedAStar:demoPanels:badOption','The AutoPlay and WaitAtEnd options must each be true or false.');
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

% The figure: by number if given, else the one with this demo's Tag
if ~isempty(options.FigNum) && ~isequal(options.FigNum,-1)
    demoFigure = figure(options.FigNum);
    set(demoFigure,'Tag',options.FigureTag);
else
    demoFigure = findobj(groot, 'Type', 'figure', 'Tag', options.FigureTag);
    if isempty(demoFigure)
        % A new figure is made taller than MATLAB's default, so the plot
        % keeps its room above the control strip
        defaultPosition = get(groot, 'DefaultFigurePosition');
        figureSize = [760 720];
        figureBottom = max(defaultPosition(2) + defaultPosition(4) - figureSize(2), 40);
        demoFigure = figure('Tag', options.FigureTag, 'Position', [defaultPosition(1) figureBottom figureSize]);
    else
        demoFigure = demoFigure(1);
        if strcmp(demoFigure.Visible, 'on')
            figure(demoFigure); % bring it to the front
        end
    end
    % Run from a demo menu (fcn_BoundedAStar_demoMenu leaves its figure on
    % groot): open beside the menu, never over it, so the menu's Close
    % stays in reach (PlotRoad bug B005)
    if isappdata(groot, 'demoMenuFigure') && ishghandle(getappdata(groot, 'demoMenuFigure'))
        fcn_INTERNAL_placeBesideMenu(demoFigure, getappdata(groot, 'demoMenuFigure'));
    end
end
clf(demoFigure);
goalText = char(strjoin(cellstr(options.Goal), ' '));
set(demoFigure, 'Name', goalText, 'NumberTitle', 'off');

% Is anyone there to press the buttons? Not under -batch, nor with a
% hidden figure
flagHidden = batchStartupOptionUsed || strcmp(demoFigure.Visible, 'off');

% The axes, between the text at the top and the control strip at the
% bottom (fcn_INTERNAL_layout places them, and keeps them placed when the
% figure is resized)
demoAxes = axes(demoFigure, 'Units', 'normalized', 'OuterPosition', [0 0.3 1 0.5]);

% The control strip along the bottom, the text boxes at the top
progressAxes = fcn_INTERNAL_makeControls(demoFigure);
if any(arrayfun(@fcn_INTERNAL_hasZoom, panels))
    fcn_INTERNAL_makeZoomControls(demoFigure);
end

% Everything the callbacks need lives in the figure's application data
state.Panels = panels;
state.Goal = goalText;
state.Axes = demoAxes;
state.ProgressAxes = progressAxes;
state.Panel = options.StartPanel;
state.Step = 1;
state.IsPlaying = logical(options.AutoPlay);
% The playing speed: while a demo menu is open (fcn_BoundedAStar_demoMenu),
% the menu session's speed, so a speed set in one demo carries to the
% next one run from the menu (Sean, Q056 A); a PlaySpeed given here other
% than the default 1 still wins
state.PlaySpeed = options.PlaySpeed;
if isequal(options.PlaySpeed, 1) && isappdata(groot, 'demoPanelsSessionSpeed')
    state.PlaySpeed = getappdata(groot, 'demoPanelsSessionSpeed');
end
state.ChangeCount = 0; % goes up whenever a button moves the reader
state.FrameCount = 0;  % frames drawn by panels' FrameFcn (frames by the clock), for tests
state.RenderedAt = []; % when the step shown was drawn (tic), set by fcn_INTERNAL_render
state.RenderedPanel = 0; % the panel drawn last: its 'demoPanels_panelTile' axes are kept while it stays
% Drawing is done in one place at a time (PlotRoad card #2, B006 and
% B007): while the play loop below runs, a button or key only asks for a
% redraw (NeedsRender) and wakes the loop, which draws; a click that comes
% while a step is being drawn (IsRendering) is queued, never started on
% top of it
state.LoopRunning = false;
state.NeedsRender = false;
state.IsRendering = false;
% The text boxes at the top, kept here so they need not be looked for at
% each step
state.GoalBox = findall(demoFigure, 'Tag', 'demoPanels_goal');
state.NarrationBox = findall(demoFigure, 'Tag', 'demoPanels_narration');
% The reader's view of a panel with AnimationControls: how much closer than
% the limits the demo set ([x y], 1 for as set) and how far off their
% center, then the limits the demo set and the limits shown
state.ViewZoom = [1 1];
state.ViewOffset = [0 0];
state.ViewBase = [];
state.ViewShown = [];
setappdata(demoFigure, 'demoPanelsState', state);
% A panel's own controls call this to have the step drawn again
setappdata(demoFigure, 'demoPanelsRedraw', @() fcn_INTERNAL_redraw(demoFigure));
set(demoFigure, 'WindowKeyPressFcn', @(figureHandle, keyEvent) fcn_INTERNAL_keyPressed(figureHandle, keyEvent));
set(demoFigure, 'SizeChangedFcn', @(figureHandle, ~) fcn_INTERNAL_layout(figureHandle));
% The plot box every step starts from. fcn_INTERNAL_layout changes it when it
% places the plot; in a figure too short for that, this first one stays. (Set
% at every start: a reused figure still holds the last demo's.)
setappdata(demoFigure, 'demoPanelsPlotBox', get(demoAxes, 'InnerPosition'));
fcn_INTERNAL_layout(demoFigure);

fcn_INTERNAL_render(demoFigure);

% Play, and wait: the loop ends when the figure is closed, or when
% playing stops and there is no reason to wait. While it runs, it does all
% the drawing: buttons and keys only ask for it (fcn_INTERNAL_requestRender).
% The state is read again first: the drawing above changed it (a stale
% copy here would undo RenderedPanel and lose the panel's kept tile)
if ishghandle(demoFigure)
    state = getappdata(demoFigure, 'demoPanelsState');
    state.LoopRunning = true;
    setappdata(demoFigure, 'demoPanelsState', state);
end
while ishghandle(demoFigure)
    state = getappdata(demoFigure, 'demoPanelsState');
    if state.NeedsRender
        % A button or key moved the reader: draw where it moved to
        fcn_INTERNAL_render(demoFigure);
        continue
    end
    if state.IsPlaying
        % Show this step for its time, then move on, unless a button
        % moved the reader meanwhile (then it is drawn at the loop's top)
        % The time spent drawing this step counts toward its time, so a
        % fast animation keeps its pace (Seconds is then the time from
        % one frame to the next, as long as drawing takes less)
        countBefore = state.ChangeCount;
        thisPanel = state.Panels(state.Panel);
        if isfield(thisPanel, 'FrameFcn') && ~isempty(thisPanel.FrameFcn)
            % Frames by the clock: draw the moments between this step and
            % the next until the step's time is up (Q082 A)
            fcn_INTERNAL_playFrames(demoFigure, countBefore);
        else
            secondsLeft = fcn_INTERNAL_secondsOf(thisPanel, state.Step)/state.PlaySpeed;
            if isfield(state, 'RenderedAt') && ~isempty(state.RenderedAt)
                secondsLeft = secondsLeft - toc(state.RenderedAt);
            end
            fcn_INTERNAL_waitOrWake(demoFigure, secondsLeft);
        end
        if ~ishghandle(demoFigure)
            break
        end
        state = getappdata(demoFigure, 'demoPanelsState');
        if state.NeedsRender
            continue   % drawn at the loop's top
        end
        if state.IsPlaying && state.ChangeCount==countBefore
            [nextPanel, nextStep, flagPastEnd] = fcn_INTERNAL_stepForward(state.Panels, state.Panel, state.Step);
            if flagPastEnd
                state.IsPlaying = false;
                setappdata(demoFigure, 'demoPanelsState', state);
                fcn_INTERNAL_updateControls(demoFigure);
            else
                state.Panel = nextPanel;
                state.Step = nextStep;
                setappdata(demoFigure, 'demoPanelsState', state);
                fcn_INTERNAL_render(demoFigure);
            end
        end
    else
        if flagHidden || ~options.WaitAtEnd
            break
        end
        % Paused or finished: wait for a button (Play wakes this up) or
        % for the figure to be closed
        uiwait(demoFigure);
    end
end
% The loop has ended: from now on a button draws at once (as when a test
% presses one after the demo has returned)
if ishghandle(demoFigure)
    state = getappdata(demoFigure, 'demoPanelsState');
    state.LoopRunning = false;
    setappdata(demoFigure, 'demoPanelsState', state);
    if state.NeedsRender
        fcn_INTERNAL_render(demoFigure);
    end
end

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
% Nothing more to plot: the panels are the plot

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
function progressAxes = fcn_INTERNAL_makeControls(demoFigure)
% Makes the control strip (layout L3, D027): a dark line, then a shaded
% strip holding the status line, the progress bar, the buttons and the
% speed; fcn_INTERNAL_layout places them. The buttons show icons drawn by
% fcn_BoundedAStar_demoIcon (standard media symbols, the same on every
% computer), so readers of any language know them; hovering over a button
% shows its words (Sean, T003). Each icon button's UserData names its
% icon, so a test can read which icon it shows.
stripColor = [0.91 0.91 0.91];
buttonColor = [0.97 0.97 0.97];
uipanel(demoFigure, 'Units', 'pixels', 'Position', [0 170 100 2], 'BorderType', 'none', ...
    'BackgroundColor', [0.37 0.37 0.37], 'Tag', 'demoPanels_separator');
strip = uipanel(demoFigure, 'Units', 'pixels', 'Position', [0 0 100 170], 'BorderType', 'none', ...
    'BackgroundColor', stripColor, 'Tag', 'demoPanels_strip');

% The status line (panel, step, playing or paused), centered
uicontrol(strip, 'Style', 'text', 'Units', 'pixels', 'Position', [20 108 60 20], 'String', '', ...
    'Tag', 'demoPanels_label', 'HorizontalAlignment', 'center', 'FontSize', 10, 'BackgroundColor', stripColor);

% The progress bar: an axes with nothing but its drawing; a click on it
% jumps to the nearest step. HandleVisibility 'off', so a demo's own
% findobj or gca never finds it.
progressAxes = axes(strip, 'Units', 'pixels', 'Position', [20 80 60 18], 'Visible', 'off', ...
    'PickableParts', 'all', 'HitTest', 'on', 'HandleVisibility', 'off', 'Tag', 'demoPanels_progress', ...
    'ButtonDownFcn', @(axesHandle, clickEvent) fcn_INTERNAL_progressClicked(axesHandle, clickEvent));
hold(progressAxes, 'on');

% The buttons: tag, icon, icon size in pixels, hover words, action. Step
% icons are drawn small and panel icons large (Sean, T003).
buttonSpecs = {
    'demoPanels_previousPanel', 'panelBack',    24, 'Back one panel (up arrow)',         'previousPanel';
    'demoPanels_previousStep',  'stepBack',     24, 'Back one step (left arrow)',        'previousStep';
    'demoPanels_play',          'pause',        28, 'Pause (space bar)',                 'play';
    'demoPanels_nextStep',      'stepForward',  24, 'Forward one step (right arrow)',    'nextStep';
    'demoPanels_nextPanel',     'panelForward', 24, 'Forward one panel (down arrow)',    'nextPanel';
    'demoPanels_slower',        'minus',        12, 'Play slower (minus key)',           'slower';
    'demoPanels_faster',        'plus',         12, 'Play faster (plus key)',            'faster';
    'demoPanels_close',         'close',        22, 'Close: end the demo (q or Escape)', 'close'};
for ith_button = 1:size(buttonSpecs,1)
    thisAction = buttonSpecs{ith_button,5};
    iconImage = fcn_BoundedAStar_demoIcon(buttonSpecs{ith_button,2}, SizePixels=buttonSpecs{ith_button,3}, BackgroundColor=buttonColor);
    if strcmp(thisAction, 'play')
        % Play / Pause is the main button: it sits in a frame with a thick
        % dark-blue border (a pushbutton has no border width of its own)
        buttonParent = uipanel(strip, 'Units', 'pixels', 'Position', [20 44 60 44], ...
            'BorderType', 'line', 'BorderWidth', 3, 'HighlightColor', [0.05 0.27 0.49], ...
            'BackgroundColor', buttonColor, 'Tag', 'demoPanels_playFrame');
        buttonUnits = 'normalized';
        buttonPosition = [0 0 1 1];
    else
        buttonParent = strip;
        buttonUnits = 'pixels';
        buttonPosition = [20 20 30 30];
    end
    uicontrol(buttonParent, 'Style', 'pushbutton', 'Units', buttonUnits, 'Position', buttonPosition, ...
        'String', '', 'CData', iconImage, 'UserData', buttonSpecs{ith_button,2}, ...
        'BackgroundColor', buttonColor, 'Tag', buttonSpecs{ith_button,1}, ...
        'TooltipString', buttonSpecs{ith_button,4}, ...
        'Callback', @(buttonHandle, ~) fcn_INTERNAL_act(ancestor(buttonHandle,'figure'), thisAction));
end

% The speed, between the small minus and plus buttons (not a button)
uicontrol(strip, 'Style', 'text', 'Units', 'pixels', 'Position', [20 12 46 18], 'String', '1.0x', ...
    'Tag', 'demoPanels_speed', 'TooltipString', 'Playing speed', 'FontSize', 10, ...
    'HorizontalAlignment', 'center', 'BackgroundColor', stripColor);

% Both Play / Pause icons, kept so they are not drawn again at each step
playIcons.play = fcn_BoundedAStar_demoIcon('play', SizePixels=28, BackgroundColor=buttonColor);
playIcons.pause = fcn_BoundedAStar_demoIcon('pause', SizePixels=28, BackgroundColor=buttonColor);
setappdata(demoFigure, 'demoPanelsPlayIcons', playIcons);
% A second Play / Pause button under the first, showing the other icon,
% hidden. Play and Pause are swapped by showing one button and hiding the
% other, never by changing a button's picture: on screen, changing the
% picture (CData) left the button blank white for about half a second
% after demo 7 had run (PlotRoad bug B006, seen 2026-12-19 in Claude's
% on-screen runs; never with the picture left alone). The Tag
% 'demoPanels_play' always names the button shown
playFrame = findobj(demoFigure, 'Tag', 'demoPanels_playFrame');
uicontrol(playFrame, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0 0 1 1], ...
    'String', '', 'CData', playIcons.play, 'UserData', 'play', 'Visible', 'off', ...
    'BackgroundColor', buttonColor, 'Tag', 'demoPanels_playHidden', ...
    'TooltipString', 'Play (space bar)', ...
    'Callback', @(buttonHandle, ~) fcn_INTERNAL_act(ancestor(buttonHandle,'figure'), 'play'));
% The goal (bold, one line) and the narration (wrapped to the figure's
% width) across the top. They are text boxes, not the axes' title, so a
% long line never runs into the plot, and they are kept when the figure is
% saved as a picture (the buttons are not).
annotation(demoFigure, 'textbox', [0.01 0.935 0.98 0.06], 'String', '', 'Tag', 'demoPanels_goal', ...
    'FontWeight', 'bold', 'FontSize', 11, 'EdgeColor', 'none', 'Interpreter', 'none', ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'FitBoxToText', 'off');
annotation(demoFigure, 'textbox', [0.01 0.80 0.98 0.135], 'String', '', 'Tag', 'demoPanels_narration', ...
    'FontSize', 10.5, 'EdgeColor', 'none', 'Interpreter', 'none', ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FitBoxToText', 'off');
end % Ends fcn_INTERNAL_makeControls

%% fcn_INTERNAL_makeZoomControls
function fcn_INTERNAL_makeZoomControls(demoFigure)
% The zoom controls of a panel with AnimationControls: zoom out, the zoom
% shown, zoom in, small, at the plot's top right corner (the place Sean
% chose in VDClass), hidden until such a panel is shown.
% fcn_INTERNAL_layout places them.
buttonColor = [0.97 0.97 0.97];
zoomSpecs = {
    'demoPanels_zoomOut', 'minus', 'Zoom out', 'zoomOut';
    'demoPanels_zoomIn',  'plus',  'Zoom in',  'zoomIn'};
for ith_button = 1:size(zoomSpecs,1)
    thisAction = zoomSpecs{ith_button,4};
    uicontrol(demoFigure, 'Style', 'pushbutton', 'Units', 'pixels', 'Position', [20 20 22 22], 'String', '', ...
        'CData', fcn_BoundedAStar_demoIcon(zoomSpecs{ith_button,2}, SizePixels=12, BackgroundColor=buttonColor), ...
        'UserData', zoomSpecs{ith_button,2}, 'BackgroundColor', buttonColor, 'Tag', zoomSpecs{ith_button,1}, ...
        'TooltipString', zoomSpecs{ith_button,3}, 'Visible', 'off', ...
        'Callback', @(buttonHandle, ~) fcn_INTERNAL_act(ancestor(buttonHandle,'figure'), thisAction));
end
uicontrol(demoFigure, 'Style', 'text', 'Units', 'pixels', 'Position', [20 20 42 18], 'String', '1.0x', ...
    'Tag', 'demoPanels_zoomShown', 'TooltipString', 'Zoom of the plot', 'FontSize', 10, 'Visible', 'off', ...
    'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1]);
end % Ends fcn_INTERNAL_makeZoomControls

%% fcn_INTERNAL_hasZoom
function flagHasZoom = fcn_INTERNAL_hasZoom(thisPanel)
% True if this panel asks for the zoom controls (AnimationControls)
flagHasZoom = isfield(thisPanel, 'AnimationControls') && ~isempty(thisPanel.AnimationControls) && ...
    logical(thisPanel.AnimationControls);
end % Ends fcn_INTERNAL_hasZoom

%% fcn_INTERNAL_layout
function fcn_INTERNAL_layout(demoFigure)
% Places the control strip and everything in it, in pixels, so the
% controls keep their sizes whatever the figure's size (layout L3, D027):
% the strip, a fixed 170 pixels tall, runs along the bottom under a dark
% line; the status line is centered at its top, the progress bar under
% it; the step and play trio is centered under the plot, with the two
% panel buttons set apart from it; the small speed row sits under Play,
% near the strip's bottom; Close is always at the bottom right. The plot
% axes fill the space between the strip and the text at the top, so a
% plot, legend or subplot never meets a control.
if ~ishghandle(demoFigure)
    return
end
state = getappdata(demoFigure, 'demoPanelsState');
figurePosition = getpixelposition(demoFigure);
figureWidth = figurePosition(3);
figureHeight = figurePosition(4);
stripHeight = 170; % 150 put the progress bar on top of Play's frame (Sean, T003, 03:58)
centerX = figureWidth/2;

set(findobj(demoFigure, 'Tag', 'demoPanels_strip'), 'Units', 'pixels', 'Position', [0 0 figureWidth stripHeight]);
set(findobj(demoFigure, 'Tag', 'demoPanels_separator'), 'Units', 'pixels', 'Position', [0 stripHeight figureWidth 2]);
set(findobj(demoFigure, 'Tag', 'demoPanels_label'), 'Position', [20 stripHeight-42 max(figureWidth-40,10) 20]);
progressWidth = max(min(460, figureWidth-220), 60);
if ~isempty(state)
    set(state.ProgressAxes, 'Units', 'pixels', 'Position', [centerX-progressWidth/2 stripHeight-70 progressWidth 18]);
end

% The trio: Play (framed) in the middle, a step button either side
set(findobj(demoFigure, 'Tag', 'demoPanels_playFrame'), 'Units', 'pixels', 'Position', [centerX-30 44 60 44]);
set(findobj(demoFigure, 'Tag', 'demoPanels_previousStep'), 'Position', [centerX-30-10-38 51 38 30]);
set(findobj(demoFigure, 'Tag', 'demoPanels_nextStep'), 'Position', [centerX+30+10 51 38 30]);
% The panel buttons, set apart from the trio (Sean, T003)
set(findobj(demoFigure, 'Tag', 'demoPanels_previousPanel'), 'Position', [centerX-30-10-38-28-42 49 42 34]);
set(findobj(demoFigure, 'Tag', 'demoPanels_nextPanel'), 'Position', [centerX+30+10+38+28 49 42 34]);
% The speed row under Play: small minus and plus close beside the speed
set(findobj(demoFigure, 'Tag', 'demoPanels_slower'), 'Position', [centerX-46 10 22 22]);
set(findobj(demoFigure, 'Tag', 'demoPanels_speed'), 'Position', [centerX-23 12 46 18]);
set(findobj(demoFigure, 'Tag', 'demoPanels_faster'), 'Position', [centerX+24 10 22 22]);
% Close: always the bottom right corner
set(findobj(demoFigure, 'Tag', 'demoPanels_close'), 'Position', [figureWidth-56 10 44 40]);

% The plot axes: the plot box (the inner position) is centered in the
% figure and held fixed, from above the legend band to the text at the
% top, so the plot never moves when a panel adds, removes or widens its
% legend (Sean, T003, 04:39 and Q057 A). Under the box: room for tick
% labels and the x label, then a band for the legend, in one or two
% centered rows (fcn_INTERNAL_placeLegend), then the strip.
legendBandHeight = 48;
axesBottom = (stripHeight + 2 + legendBandHeight + 46)/figureHeight;
% Above the box: the narration ends at 0.80, and a step's own title needs
% about 20 pixels under it. In a figure 720 pixels tall or more, 0.77
% leaves that; in a shorter one the box ends lower, to keep the same 21.6
% pixels (0.03 of 720)
axesTop = min(0.77, 0.80 - 21.6/figureHeight);
if ~isempty(state) && axesBottom < axesTop - 0.05
    plotBox = [0.10 axesBottom 0.80 axesTop-axesBottom];
    setappdata(demoFigure, 'demoPanelsPlotBox', plotBox); % each step starts from it (fcn_INTERNAL_render)
    % With a color bar shown (the reader has resized the figure), the axes
    % are not placed here but by drawing the step again, below: placed while
    % they hold a color bar, they take the whole box from then on, and the
    % bar's label is cut off at the figure's edge
    flagHasColorbar = ~isempty(findall(demoFigure, 'Type', 'colorbar'));
    if ~flagHasColorbar
        set(state.Axes, 'Units', 'normalized', 'PositionConstraint', 'innerposition', 'InnerPosition', plotBox);
    end
    % The zoom controls, if any panel has them: inside the plot box's top
    % right corner
    zoomRight = 0.90*figureWidth - 6;
    zoomBottom = axesTop*figureHeight - 28;
    set(findobj(demoFigure, 'Tag', 'demoPanels_zoomIn'), 'Position', [zoomRight-22 zoomBottom 22 22]);
    set(findobj(demoFigure, 'Tag', 'demoPanels_zoomShown'), 'Position', [zoomRight-66 zoomBottom+2 42 18]);
    set(findobj(demoFigure, 'Tag', 'demoPanels_zoomOut'), 'Position', [zoomRight-90 zoomBottom 22 22]);
    fcn_INTERNAL_placeLegend(demoFigure);
    fcn_INTERNAL_drawProgress(demoFigure); % its marker box is sized in pixels
    if flagHasColorbar
        fcn_INTERNAL_redraw(demoFigure);
    end
end
end % Ends fcn_INTERNAL_layout

%% fcn_INTERNAL_placeLegend
function fcn_INTERNAL_placeLegend(demoFigure)
% Puts the plot's legend, if it has one, in the band under the plot:
% horizontal, centered, in one row, or in two (or more) if one row is
% wider than the figure. Location 'none' keeps MATLAB from moving the
% plot to make room for it (Sean, Q057 A).
state = getappdata(demoFigure, 'demoPanelsState');
if isempty(state) || ~ishghandle(state.Axes)
    return
end
legendHandle = get(state.Axes, 'Legend');
if isempty(legendHandle) || ~isvalid(legendHandle)
    return
end
figurePosition = getpixelposition(demoFigure);
numEntries = numel(legendHandle.String);
set(legendHandle, 'Orientation', 'horizontal', 'Location', 'none', 'Units', 'pixels');
% If the rows are taller than the band has room for (about 3 rows at the
% usual text size), the text is made smaller, a point at a time, down to 6
% points (VDClass W112: a 4th row reached the x label)
maxLegendHeight = 50;
smallestFont = 6;
while true
    numColumns = max(numEntries,1);
    set(legendHandle, 'NumColumns', numColumns);
    legendPixels = get(legendHandle, 'Position');
    while legendPixels(3) > figurePosition(3) - 20 && numColumns > 1
        numColumns = numColumns - 1;
        set(legendHandle, 'NumColumns', numColumns);
        legendPixels = get(legendHandle, 'Position');
    end
    if legendPixels(4) <= maxLegendHeight || legendHandle.FontSize <= smallestFont
        break
    end
    set(legendHandle, 'FontSize', max(legendHandle.FontSize - 1, smallestFont));
end
bandBottom = 170 + 2 + 6; % just above the strip and its line
set(legendHandle, 'Position', [(figurePosition(3) - legendPixels(3))/2, bandBottom, legendPixels(3), legendPixels(4)]);
set(legendHandle, 'Units', 'normalized');
end % Ends fcn_INTERNAL_placeLegend

%% fcn_INTERNAL_drawProgress
function fcn_INTERNAL_drawProgress(demoFigure)
% The progress bar (D027): light grey, darker up to the current step; a
% dark tick between panels; a dot for each step, black for the steps
% played and the current one, grey for the rest; and a clear box on the
% current step's dot. Its x axis counts steps: step k of the whole demo
% sits at x = k - 0.5. The bar's pieces are made once, and made again only
% if the bar's width changes; at each step only what differs is changed.
state = getappdata(demoFigure, 'demoPanelsState');
progressAxes = state.ProgressAxes;
stepCounts = [state.Panels.Nsteps];
numStepsTotal = sum(stepCounts);
currentStep = sum(stepCounts(1:state.Panel-1)) + state.Step;
axesPixels = getpixelposition(progressAxes);
barParts = getappdata(progressAxes, 'demoPanelsBarParts');
if isempty(barParts) || barParts.PixelWidth ~= axesPixels(3)
    barParts = fcn_INTERNAL_makeProgressParts(progressAxes, state.Panels, axesPixels(3));
    setappdata(progressAxes, 'demoPanelsBarParts', barParts);
end

% The darker part, up to the current step
set(barParts.PlayedBar, 'Position', [0 0.32 currentStep-0.5 0.36]);
% The ticks between panels, darker once passed
panelEnds = cumsum(stepCounts(1:end-1));
for ith_tick = 1:numel(panelEnds)
    if panelEnds(ith_tick) < currentStep
        set(barParts.Ticks(ith_tick), 'Color', [0.17 0.17 0.17]);
    else
        set(barParts.Ticks(ith_tick), 'Color', [0.37 0.37 0.37]);
    end
end
% The dots: black for the steps played, grey for the rest
if ~isempty(barParts.PlayedDots)
    playedSteps = 1:currentStep;
    laterSteps = currentStep+1:numStepsTotal;
    set(barParts.PlayedDots, 'XData', playedSteps-0.5, 'YData', 0.5*ones(size(playedSteps)));
    set(barParts.LaterDots, 'XData', laterSteps-0.5, 'YData', 0.5*ones(size(laterSteps)));
end
% The marker: a clear box, 16 pixels square, on the current step's dot
boxHalfWidth = 8*numStepsTotal/max(axesPixels(3),1);
set(barParts.Marker, 'Position', [currentStep-0.5-boxHalfWidth 0.03 2*boxHalfWidth 0.94]);
end % Ends fcn_INTERNAL_drawProgress

%% fcn_INTERNAL_makeProgressParts
function barParts = fcn_INTERNAL_makeProgressParts(progressAxes, panels, pixelWidth)
% Makes the progress bar's pieces, and returns the handles of those that
% change from step to step (fcn_INTERNAL_drawProgress sets them)
delete(allchild(progressAxes));
stepCounts = [panels.Nsteps];
numStepsTotal = sum(stepCounts);
set(progressAxes, 'XLim', [0 numStepsTotal], 'YLim', [0 1]);
darkGrey = [0.17 0.17 0.17];
midGrey = [0.53 0.53 0.53];
barParts.PixelWidth = pixelWidth;
rectangle(progressAxes, 'Position', [0 0.32 numStepsTotal 0.36], 'FaceColor', [0.82 0.82 0.82], 'EdgeColor', 'none', 'PickableParts', 'none');
barParts.PlayedBar = rectangle(progressAxes, 'Position', [0 0.32 0.5 0.36], 'FaceColor', midGrey, 'EdgeColor', 'none', 'PickableParts', 'none');
panelEnds = cumsum(stepCounts(1:end-1));
barParts.Ticks = gobjects(1, numel(panelEnds));
for ith_tick = 1:numel(panelEnds)
    barParts.Ticks(ith_tick) = line(progressAxes, panelEnds(ith_tick)*[1 1], [0.08 0.92], 'LineWidth', 2, 'PickableParts', 'none');
end
% A dot per step, unless the steps sit closer than 5 pixels apart (a long
% animation): then the bar's darker part alone shows how far it has played
barParts.PlayedDots = [];
barParts.LaterDots = [];
if pixelWidth/numStepsTotal >= 5
    barParts.PlayedDots = line(progressAxes, 0.5, 0.5, 'LineStyle', 'none', 'Marker', 'o', ...
        'MarkerSize', 4, 'MarkerFaceColor', [0 0 0], 'MarkerEdgeColor', [0 0 0], 'PickableParts', 'none');
    barParts.LaterDots = line(progressAxes, 0.5, 0.5, 'LineStyle', 'none', 'Marker', 'o', ...
        'MarkerSize', 4, 'MarkerFaceColor', midGrey, 'MarkerEdgeColor', midGrey, 'PickableParts', 'none');
end
% The marks (a panel's Marks field): a blue tick through the bar with a
% small triangle above it, at each step worth jumping to. A click near one
% lands on it (fcn_INTERNAL_jumpToStep).
markSteps = fcn_INTERNAL_markSteps(panels);
markBlue = [0.05 0.27 0.49];
for ith_mark = 1:numel(markSteps)
    line(progressAxes, (markSteps(ith_mark)-0.5)*[1 1], [0.05 0.95], 'Color', markBlue, 'LineWidth', 2, ...
        'Tag', 'demoPanels_progressMark', 'PickableParts', 'none', 'Clipping', 'off');
    line(progressAxes, markSteps(ith_mark)-0.5, 1.12, 'LineStyle', 'none', 'Marker', 'v', 'MarkerSize', 5, ...
        'MarkerFaceColor', markBlue, 'MarkerEdgeColor', markBlue, 'PickableParts', 'none', 'Clipping', 'off');
end
% The marker, a clear box, last, so it is drawn over the rest
barParts.Marker = rectangle(progressAxes, 'Position', [0 0.03 1 0.94], ...
    'FaceColor', 'none', 'EdgeColor', darkGrey, 'LineWidth', 1.5, 'Tag', 'demoPanels_progressMarker', 'PickableParts', 'none');
end % Ends fcn_INTERNAL_makeProgressParts

%% fcn_INTERNAL_progressClicked
function fcn_INTERNAL_progressClicked(progressAxes, clickEvent)
% A click on the progress bar jumps to the nearest step (Q049 A). The
% click's point comes in its event data (IntersectionPoint, in the bar's
% own units), so a test can give one too.
clickedPoint = clickEvent.IntersectionPoint;
fcn_INTERNAL_jumpToStep(ancestor(progressAxes, 'figure'), clickedPoint(1));
end % Ends fcn_INTERNAL_progressClicked

%% fcn_INTERNAL_jumpToStep
function fcn_INTERNAL_jumpToStep(demoFigure, clickedX)
% Moves to the step nearest x on the progress bar, pausing, as a step
% button does. A click within 8 pixels of a mark lands exactly on the
% mark, so a reader can hit one in a long animation without aiming for a
% single frame.
state = getappdata(demoFigure, 'demoPanelsState');
stepCounts = [state.Panels.Nsteps];
stepNumber = min(max(ceil(clickedX), 1), sum(stepCounts));
markSteps = fcn_INTERNAL_markSteps(state.Panels);
if ~isempty(markSteps)
    axesPixels = getpixelposition(state.ProgressAxes);
    snapDistance = 8*sum(stepCounts)/max(axesPixels(3),1); % 8 pixels, in steps
    [nearestDistance, nearestMark] = min(abs((markSteps - 0.5) - clickedX));
    if nearestDistance <= snapDistance
        stepNumber = markSteps(nearestMark);
    end
end
panelEnds = cumsum(stepCounts);
state.Panel = find(stepNumber <= panelEnds, 1, 'first');
state.Step = stepNumber - (panelEnds(state.Panel) - stepCounts(state.Panel));
state.IsPlaying = false;
state.ChangeCount = state.ChangeCount + 1;
setappdata(demoFigure, 'demoPanelsState', state);
fcn_INTERNAL_requestRender(demoFigure);
uiresume(demoFigure);
end % Ends fcn_INTERNAL_jumpToStep

%% fcn_INTERNAL_markSteps
function markSteps = fcn_INTERNAL_markSteps(panels)
% Every panel's Marks, counted as steps of the whole demo (step k of the
% whole demo sits at x = k - 0.5 on the progress bar), in order
markSteps = zeros(1,0);
if ~isfield(panels, 'Marks')
    return
end
stepsBefore = 0;
for ith_panel = 1:numel(panels)
    thesePanelMarks = panels(ith_panel).Marks;
    markSteps = [markSteps, stepsBefore + thesePanelMarks(:)']; %#ok<AGROW>
    stepsBefore = stepsBefore + panels(ith_panel).Nsteps;
end
end % Ends fcn_INTERNAL_markSteps

%% fcn_INTERNAL_act
function fcn_INTERNAL_act(demoFigure, action)
% What a button (or its key) does. Any move pauses the playing; Play
% toggles it; Close closes the figure. The moved-to step is drawn at once.
if ~ishghandle(demoFigure)
    return
end
% Close: deleting the figure ends the main loop (it checks ishghandle)
if strcmp(action, 'close')
    delete(demoFigure);
    return
end
state = getappdata(demoFigure, 'demoPanelsState');
% Slower and faster change only the speed: no pause, no redraw, and the
% step being shown keeps going (the new speed counts from the next step)
if any(strcmp(action, {'slower','faster'}))
    state.PlaySpeed = fcn_INTERNAL_nextSpeed(state.PlaySpeed, action);
    if isappdata(groot, 'demoPanelsSessionSpeed')
        setappdata(groot, 'demoPanelsSessionSpeed', state.PlaySpeed); % the next demo from the menu starts at it
    end
    setappdata(demoFigure, 'demoPanelsState', state);
    fcn_INTERNAL_updateControls(demoFigure);
    return
end
% The zoom controls change only the limits shown: no pause, no redraw
if any(strcmp(action, {'zoomOut','zoomIn'}))
    fcn_INTERNAL_changeZoom(demoFigure, strcmp(action, 'zoomIn'));
    return
end
switch action
    case 'play'
        state.IsPlaying = ~state.IsPlaying;
        if state.IsPlaying
            % Playing from the very end starts again at the first panel
            [~, ~, flagPastEnd] = fcn_INTERNAL_stepForward(state.Panels, state.Panel, state.Step);
            if flagPastEnd
                state.Panel = 1;
                state.Step = 1;
            end
        end
    case 'previousPanel'
        state.IsPlaying = false;
        state.Panel = max(state.Panel-1, 1);
        state.Step = 1;
    case 'nextPanel'
        state.IsPlaying = false;
        state.Panel = min(state.Panel+1, numel(state.Panels));
        state.Step = 1;
    case 'previousStep'
        state.IsPlaying = false;
        if state.Step > 1
            state.Step = state.Step - 1;
        elseif state.Panel > 1
            state.Panel = state.Panel - 1;
            state.Step = state.Panels(state.Panel).Nsteps;
        end
    case 'nextStep'
        state.IsPlaying = false;
        [nextPanel, nextStep, flagPastEnd] = fcn_INTERNAL_stepForward(state.Panels, state.Panel, state.Step);
        if ~flagPastEnd
            state.Panel = nextPanel;
            state.Step = nextStep;
        end
end
state.ChangeCount = state.ChangeCount + 1;
setappdata(demoFigure, 'demoPanelsState', state);
fcn_INTERNAL_requestRender(demoFigure);
% Wake the main loop if it is waiting, so that Play takes effect
uiresume(demoFigure);
end % Ends fcn_INTERNAL_act

%% fcn_INTERNAL_requestRender
function fcn_INTERNAL_requestRender(demoFigure)
% A button or key asks for the step it moved to to be drawn. While the
% play loop runs, or while a step is being drawn, the request is only
% noted (NeedsRender), and the loop, or the drawing under way, draws it
% once the callback has returned: no drawing happens inside a button's
% own callback (PlotRoad card #2, B006: the Play button turned blank white
% when its picture changed while it was being pressed), and a second
% drawing never starts on top of a first (B007). With no loop running (the
% demo has returned, as in the tests), it draws at once.
state = getappdata(demoFigure, 'demoPanelsState');
if state.LoopRunning || state.IsRendering
    state.NeedsRender = true;
    setappdata(demoFigure, 'demoPanelsState', state);
    return
end
fcn_INTERNAL_render(demoFigure);
% A click during that drawing was queued: draw again until none is left
while ishghandle(demoFigure)
    state = getappdata(demoFigure, 'demoPanelsState');
    if ~state.NeedsRender || state.LoopRunning
        break
    end
    fcn_INTERNAL_render(demoFigure);
end
end % Ends fcn_INTERNAL_requestRender

%% fcn_INTERNAL_redraw
function fcn_INTERNAL_redraw(demoFigure)
% Draws the step shown again: what a panel's own controls call after they
% change something the drawing depends on (application data
% 'demoPanelsRedraw'). Playing or paused stays as it was.
if ishghandle(demoFigure)
    fcn_INTERNAL_requestRender(demoFigure);
end
if ishghandle(demoFigure)
    uiresume(demoFigure); % wake the main loop if it is waiting, to draw it
end
end % Ends fcn_INTERNAL_redraw

%% fcn_INTERNAL_readView
function fcn_INTERNAL_readView(demoFigure)
% Before a zoom or a new drawing: if the reader has zoomed or moved the plot
% with the mouse since it was last shown (its limits are no longer the ones
% this function's partner, fcn_INTERNAL_applyView, left), takes that as the
% view to keep
state = getappdata(demoFigure, 'demoPanelsState');
if isempty(state.ViewShown)
    return
end
limitsNow = fcn_INTERNAL_plainLimits(state.Axes);
if isempty(limitsNow)
    return
end
baseWidths = diff(state.ViewBase, 1, 2);
if all(abs(limitsNow - state.ViewShown) <= 1E-6*diff(state.ViewShown,1,2), 'all')
    return % as it was left
end
state.ViewZoom = (baseWidths./diff(limitsNow, 1, 2))';
state.ViewOffset = (mean(limitsNow, 2) - mean(state.ViewBase, 2))';
state.ViewShown = limitsNow;
setappdata(demoFigure, 'demoPanelsState', state);
end % Ends fcn_INTERNAL_readView

%% fcn_INTERNAL_applyView
function fcn_INTERNAL_applyView(demoFigure)
% After a drawing has set its limits (the base): shows them zoomed and moved
% as the reader has it, and remembers both. Only for a panel with
% AnimationControls, and only for plain number axes that are shown.
state = getappdata(demoFigure, 'demoPanelsState');
state.ViewBase = [];
state.ViewShown = [];
baseLimits = [];
if fcn_INTERNAL_hasZoom(state.Panels(state.Panel)) && strcmp(get(state.Axes,'Visible'),'on')
    baseLimits = fcn_INTERNAL_plainLimits(state.Axes);
end
if ~isempty(baseLimits)
    if any(state.ViewZoom ~= 1) || any(state.ViewOffset ~= 0)
        halfWidths = diff(baseLimits, 1, 2)/2./state.ViewZoom';
        centers = mean(baseLimits, 2) + state.ViewOffset';
        set(state.Axes, 'XLim', centers(1) + halfWidths(1)*[-1 1], 'YLim', centers(2) + halfWidths(2)*[-1 1]);
    end
    state.ViewBase = baseLimits;
    state.ViewShown = fcn_INTERNAL_plainLimits(state.Axes);
    set(findobj(demoFigure, 'Tag', 'demoPanels_zoomShown'), 'String', fcn_INTERNAL_timesText(sqrt(prod(state.ViewZoom))));
end
setappdata(demoFigure, 'demoPanelsState', state);
end % Ends fcn_INTERNAL_applyView

%% fcn_INTERNAL_restoreBase
function fcn_INTERNAL_restoreBase(demoFigure)
% Puts back the limits the drawing itself set, so a zoom is never applied
% on top of a zoom
state = getappdata(demoFigure, 'demoPanelsState');
if ~isempty(state.ViewBase) && ~isequal(state.ViewBase, state.ViewShown)
    set(state.Axes, 'XLim', state.ViewBase(1,:), 'YLim', state.ViewBase(2,:));
end
end % Ends fcn_INTERNAL_restoreBase

%% fcn_INTERNAL_changeZoom
function fcn_INTERNAL_changeZoom(demoFigure, flagZoomIn)
% One zoom step in or out, about the middle of what is shown. Back at 1.0x
% the plot is also centered again.
fcn_INTERNAL_readView(demoFigure);
state = getappdata(demoFigure, 'demoPanelsState');
zoomLadder = [0.25 1/3 0.5 2/3 1 1.5 2 3 4 6 8];
oldZoom = sqrt(prod(state.ViewZoom));
newZoom = fcn_INTERNAL_nextOnLadder(zoomLadder, oldZoom, flagZoomIn);
state.ViewZoom = state.ViewZoom*(newZoom/oldZoom);
if newZoom == 1
    state.ViewZoom = [1 1];
    state.ViewOffset = [0 0];
end
setappdata(demoFigure, 'demoPanelsState', state);
if ~state.IsRendering && ~isempty(state.ViewBase)
    % (while a step is being drawn, that drawing shows the new zoom)
    fcn_INTERNAL_restoreBase(demoFigure);
    fcn_INTERNAL_applyView(demoFigure);
end
end % Ends fcn_INTERNAL_changeZoom

%% fcn_INTERNAL_plainLimits
function plainLimits = fcn_INTERNAL_plainLimits(thisAxes)
% The axes' limits as [x; y] rows, or [] if they are not plain numbers on
% linear scales (dates, categories and log scales are not zoomed)
plainLimits = [];
xLimits = get(thisAxes, 'XLim');
yLimits = get(thisAxes, 'YLim');
if isnumeric(xLimits) && isnumeric(yLimits) && strcmp(get(thisAxes,'XScale'),'linear') && strcmp(get(thisAxes,'YScale'),'linear')
    plainLimits = double([xLimits; yLimits]);
end
end % Ends fcn_INTERNAL_plainLimits

%% fcn_INTERNAL_waitOrWake
function fcn_INTERNAL_waitOrWake(demoFigure, secondsToWait)
% Waits up to secondsToWait, in short slices, so that a button pressed
% meanwhile is drawn at once instead of after the step's full time; stops
% early if the figure is closed or a redraw is asked for
waitClock = tic;
while toc(waitClock) < secondsToWait
    pause(min(0.05, max(secondsToWait - toc(waitClock), 0)));
    if ~ishghandle(demoFigure)
        return
    end
    state = getappdata(demoFigure, 'demoPanelsState');
    if state.NeedsRender
        return
    end
end
if secondsToWait <= 0
    pause(0);   % still let waiting callbacks run, as pause(0) did before
end
end % Ends fcn_INTERNAL_waitOrWake

%% fcn_INTERNAL_playFrames
function fcn_INTERNAL_playFrames(demoFigure, countBefore)
% Frames by the clock (PlotRoad T008, Q082 A): while the step shown is
% playing, calls the panel's FrameFcn again and again with how far the
% clock has gone through the step (fraction, above 0 and below 1), so the
% animation moves smoothly between one step and the next at any speed.
% The fraction grows by the time each frame took times the speed, read
% again every frame, so a speed change takes effect at once. Stops when
% the step's time is up, the figure is closed, a button asks for a
% redraw, or playing stops. Frames come at most 60 per second; each one
% also lets waiting button presses run (drawnow).
maxFramesPerSecond = 60;
state = getappdata(demoFigure, 'demoPanelsState');
thisPanel = state.Panels(state.Panel);
stepIndex = state.Step;
stepSeconds = fcn_INTERNAL_secondsOf(thisPanel, stepIndex);
if stepSeconds <= 0
    pause(0);   % no time to fill: let waiting callbacks run, then move on
    return
end
% The drawing of the step itself already used part of its time
if isfield(state, 'RenderedAt') && ~isempty(state.RenderedAt)
    fraction = toc(state.RenderedAt)*state.PlaySpeed/stepSeconds;
else
    fraction = 0;
end
frameClock = tic;
while fraction < 1
    % Draw the moment the clock has reached, keeping the reader's zoom
    fcn_INTERNAL_readView(demoFigure);
    fcn_INTERNAL_restoreBase(demoFigure);
    try
        frameLines = thisPanel.FrameFcn(state.Axes, stepIndex, fraction);
    catch frameError
        if ~ishghandle(demoFigure)
            return % closed while the frame was being drawn: not an error
        end
        rethrow(frameError);
    end
    if ~ishghandle(demoFigure)
        return
    end
    fcn_INTERNAL_applyView(demoFigure);
    if ~isempty(frameLines)
        fcn_INTERNAL_setText(state.NarrationBox, [thisPanel.Lines(:); frameLines(:)]);
    end
    drawnow;   % shows the frame and runs any button press waiting
    if ~ishghandle(demoFigure)
        return
    end
    state = getappdata(demoFigure, 'demoPanelsState');
    state.FrameCount = state.FrameCount + 1;
    setappdata(demoFigure, 'demoPanelsState', state);
    if state.NeedsRender || ~state.IsPlaying || state.ChangeCount~=countBefore
        return
    end
    % Not faster than maxFramesPerSecond: a quick frame waits the rest
    secondsUsed = toc(frameClock);
    if secondsUsed < 1/maxFramesPerSecond
        pause(1/maxFramesPerSecond - secondsUsed);
    end
    fraction = fraction + toc(frameClock)*state.PlaySpeed/stepSeconds;
    frameClock = tic;
end
end % Ends fcn_INTERNAL_playFrames

%% fcn_INTERNAL_keyPressed
function fcn_INTERNAL_keyPressed(demoFigure, keyEvent)
% The keyboard does what the buttons do. Minus and plus are read from the
% typed character, so the number pad's keys work too ('=' is the plus
% key without shift).
try
    typedCharacter = keyEvent.Character;
catch
    typedCharacter = ''; % a key event made by a test may have no Character
end
if any(strcmp(typedCharacter, {'-','_'}))
    fcn_INTERNAL_act(demoFigure, 'slower');
    return
elseif any(strcmp(typedCharacter, {'+','='}))
    fcn_INTERNAL_act(demoFigure, 'faster');
    return
end
switch keyEvent.Key
    case 'leftarrow'
        fcn_INTERNAL_act(demoFigure, 'previousStep');
    case 'rightarrow'
        fcn_INTERNAL_act(demoFigure, 'nextStep');
    case {'uparrow','pageup'}
        fcn_INTERNAL_act(demoFigure, 'previousPanel');
    case {'downarrow','pagedown'}
        fcn_INTERNAL_act(demoFigure, 'nextPanel');
    case 'space'
        fcn_INTERNAL_act(demoFigure, 'play');
    case {'q','escape'}
        fcn_INTERNAL_act(demoFigure, 'close');
end
end % Ends fcn_INTERNAL_keyPressed

%% fcn_INTERNAL_stepForward
function [nextPanel, nextStep, flagPastEnd] = fcn_INTERNAL_stepForward(panels, thisPanel, thisStep)
% The step after this one: the next step of this panel, or the first step
% of the next panel; flagPastEnd is true if this is the last step of all
nextPanel = thisPanel;
nextStep = thisStep + 1;
flagPastEnd = false;
if nextStep > panels(thisPanel).Nsteps
    nextPanel = thisPanel + 1;
    nextStep = 1;
    if nextPanel > numel(panels)
        nextPanel = thisPanel;
        nextStep = thisStep;
        flagPastEnd = true;
    end
end
end % Ends fcn_INTERNAL_stepForward

%% fcn_INTERNAL_nextSpeed
function newSpeed = fcn_INTERNAL_nextSpeed(oldSpeed, action)
% The next speed along the ladder, slower or faster. A speed off the
% ladder (a test's 1000) moves to the nearest rung in that direction;
% at either end it stays.
speedLadder = [0.25 1/3 0.5 2/3 1 1.5 2 3 4];
newSpeed = fcn_INTERNAL_nextOnLadder(speedLadder, oldSpeed, strcmp(action, 'faster'));
end % Ends fcn_INTERNAL_nextSpeed

%% fcn_INTERNAL_nextOnLadder
function newValue = fcn_INTERNAL_nextOnLadder(ladder, oldValue, flagUp)
% The next value up or down a ladder of values (speeds, zooms); a value
% already past the end stays as it is
tolerance = 1E-6;
if flagUp
    nextRung = find(ladder > oldValue + tolerance, 1, 'first');
else
    nextRung = find(ladder < oldValue - tolerance, 1, 'last');
end
if isempty(nextRung)
    newValue = oldValue;
else
    newValue = ladder(nextRung);
end
end % Ends fcn_INTERNAL_nextOnLadder

%% fcn_INTERNAL_secondsOf
function seconds = fcn_INTERNAL_secondsOf(thisPanel, thisStep)
% How long a step is shown while playing
if isscalar(thisPanel.Seconds)
    seconds = thisPanel.Seconds;
else
    seconds = thisPanel.Seconds(thisStep);
end
end % Ends fcn_INTERNAL_secondsOf

%% fcn_INTERNAL_placeBesideMenu
function fcn_INTERNAL_placeBesideMenu(demoFigure, menuFigure)
% Moves the demo's figure beside the demo menu's, on the menu's screen:
% to its right if there is room, else to its left, else as far right as
% the screen allows (so at least the menu's left side, with its rows, and
% usually its Close button stay uncovered). Tops are lined up.
menuPosition = getpixelposition(menuFigure);   % [left bottom width height], inside the frame
demoPosition = getpixelposition(demoFigure);
gap = 16; % room for the window frames
monitors = get(groot, 'MonitorPositions');
menuCenter = menuPosition(1:2) + menuPosition(3:4)/2;
onMonitor = find(menuCenter(1) >= monitors(:,1) & menuCenter(1) < monitors(:,1)+monitors(:,3), 1);
if isempty(onMonitor)
    onMonitor = 1;
end
screen = monitors(onMonitor,:);
rightLeft = menuPosition(1) + menuPosition(3) + gap;
leftLeft = menuPosition(1) - gap - demoPosition(3);
if rightLeft + demoPosition(3) <= screen(1) + screen(3)
    newLeft = rightLeft;
elseif leftLeft >= screen(1)
    newLeft = leftLeft;
else
    newLeft = screen(1) + screen(3) - demoPosition(3);
end
newBottom = menuPosition(2) + menuPosition(4) - demoPosition(4); % tops lined up
newBottom = max(newBottom, screen(2) + 40);
setpixelposition(demoFigure, [newLeft newBottom demoPosition(3) demoPosition(4)]);
end % Ends fcn_INTERNAL_placeBesideMenu

%% fcn_INTERNAL_render
function fcn_INTERNAL_render(demoFigure)
% Draws the panel and step the state names, from scratch: clears the
% axes, calls the panel's drawing function, then writes the goal, the
% narration and the label, and shows the Play or the Pause button
renderClock = tic; % the playing loop counts the drawing time toward the step's time
fcn_INTERNAL_readView(demoFigure); % a zoom the reader made with the mouse
state = getappdata(demoFigure, 'demoPanelsState');
state.RenderedAt = renderClock;
flagNewPanel = state.Panel ~= state.RenderedPanel;
state.RenderedPanel = state.Panel;
if flagNewPanel
    state.ViewZoom = [1 1]; % each panel starts as its demo shows it
    state.ViewOffset = [0 0];
end
state.ViewBase = [];  % unknown until this drawing has set its limits
state.ViewShown = [];
state.NeedsRender = false;   % this drawing answers any request so far
state.IsRendering = true;    % a click from now until the end is queued
setappdata(demoFigure, 'demoPanelsState', state);
renderGuard = onCleanup(@() fcn_INTERNAL_renderDone(demoFigure)); % even if the drawing errors
demoAxes = state.Axes;
% Tiles an earlier step made go, and the main axes come back
% (map axes too: PlotRoad's latitude-longitude panels draw on geoaxes;
% PlotRoad Q033 A)
delete(findall(demoFigure, 'Type', 'axes', 'Tag', 'demoPanels_tile'));
delete(findall(demoFigure, 'Type', 'geoaxes', 'Tag', 'demoPanels_tile'));
% Panel tiles stay while the panel stays, so an animation can keep one map
% (or other costly axes) for all its frames and redraw only what moves;
% they go when the panel changes (PlotRoad bug B007, Q047 C)
if flagNewPanel
    delete(findall(demoFigure, 'Type', 'axes', 'Tag', 'demoPanels_panelTile'));
    delete(findall(demoFigure, 'Type', 'geoaxes', 'Tag', 'demoPanels_panelTile'));
    % A panel's own controls go with it, and the zoom controls show only
    % on a panel that asks for them
    delete(findall(demoFigure, 'Type', 'uicontrol', 'Tag', 'demoPanels_panelControl'));
    zoomControls = findobj(demoFigure, '-regexp', 'Tag', '^demoPanels_zoom(Out|Shown|In)$');
    if fcn_INTERNAL_hasZoom(state.Panels(state.Panel))
        set(zoomControls, 'Visible', 'on');
    else
        set(zoomControls, 'Visible', 'off');
    end
end
% The main axes as new: empty, shown, with MATLAB's default look, so that
% nothing another step set (limits, scales, ticks, labels, colours) is left
% over (VDClass W112). The plot box is the one kept by the layout, never
% read back from the axes: a color bar makes the axes narrower, and they stay
% so when it goes, so the plot would shrink at every step (PlotRoad W040;
% test case 90005).
legend(demoAxes, 'off');
colorbar(demoAxes, 'off');
plotBox = getappdata(demoFigure, 'demoPanelsPlotBox');
cla(demoAxes, 'reset');
set(demoAxes, 'Units', 'normalized', 'PositionConstraint', 'innerposition', 'InnerPosition', plotBox);
hold(demoAxes, 'on');
thisPanel = state.Panels(state.Panel);
try
    stepLines = thisPanel.DrawFcn(demoAxes, state.Step);
catch drawError
    if ~ishghandle(demoFigure)
        return % closed while the step was being drawn: not an error
    end
    rethrow(drawError);
end
if ~ishghandle(demoFigure)
    return
end
% With zoom controls, the zoom is kept, and MATLAB's own toolbar, which
% would appear at the same place, is taken off. (Not hidden with
% Toolbar.Visible: reading Toolbar after a reset makes a new toolbar each
% time, the old ones stay, and each step gets slower than the last; test
% case 90004.)
if fcn_INTERNAL_hasZoom(thisPanel)
    demoAxes.Toolbar = [];
end
fcn_INTERNAL_applyView(demoFigure);
countText = sprintf('Panel %.0f of %.0f, step %.0f of %.0f', state.Panel, numel(state.Panels), state.Step, thisPanel.Nsteps);
if isempty(state.Goal)
    goalLine = countText;
else
    goalLine = sprintf('%s   [%s]', state.Goal, countText);
end
fcn_INTERNAL_setText(state.GoalBox, goalLine);
fcn_INTERNAL_setText(state.NarrationBox, [thisPanel.Lines(:); stepLines(:)]);
fcn_INTERNAL_placeLegend(demoFigure);
fcn_INTERNAL_drawProgress(demoFigure);
fcn_INTERNAL_updateControls(demoFigure);
drawnow;
end % Ends fcn_INTERNAL_render

%% fcn_INTERNAL_setText
function fcn_INTERNAL_setText(textBox, newText)
% Changes a text box only when its words differ: setting them again, even
% unchanged, makes MATLAB lay the box out again (about 8 ms a step)
if ~isequal(get(textBox, 'String'), newText)
    set(textBox, 'String', newText);
end
end % Ends fcn_INTERNAL_setText

%% fcn_INTERNAL_renderDone
function fcn_INTERNAL_renderDone(demoFigure)
% Ends a drawing: clicks from now on may draw again
if ishghandle(demoFigure)
    state = getappdata(demoFigure, 'demoPanelsState');
    state.IsRendering = false;
    setappdata(demoFigure, 'demoPanelsState', state);
end
end % Ends fcn_INTERNAL_renderDone

%% fcn_INTERNAL_updateControls
function fcn_INTERNAL_updateControls(demoFigure)
% The status line gives the panel and step; the speed shows between
% slower and faster; the Play button shows what a click will do (two thin
% bars while playing, a triangle while paused), and its hover text says
% it in words
state = getappdata(demoFigure, 'demoPanelsState');
playIcons = getappdata(demoFigure, 'demoPanelsPlayIcons');
labelHandle = findobj(demoFigure, 'Tag', 'demoPanels_label');
playHandle = findobj(demoFigure, 'Tag', 'demoPanels_play');
speedHandle = findobj(demoFigure, 'Tag', 'demoPanels_speed');
countText = sprintf('Panel %.0f of %.0f, step %.0f of %.0f', state.Panel, numel(state.Panels), state.Step, state.Panels(state.Panel).Nsteps);
set(speedHandle, 'String', fcn_INTERNAL_timesText(state.PlaySpeed));
if state.IsPlaying
    newIcon = 'pause';
    set(labelHandle, 'String', [countText '  (playing)']);
else
    newIcon = 'play';
    set(labelHandle, 'String', [countText '  (paused)']);
end
if ~strcmp(get(playHandle, 'UserData'), newIcon)
    % Show the other button (it holds the other icon) and hide this one;
    % the Tag moves with it. No button's picture is changed: that left
    % the button blank white on screen (PlotRoad bug B006)
    hiddenHandle = findobj(demoFigure, 'Tag', 'demoPanels_playHidden');
    if isscalar(hiddenHandle) && strcmp(get(hiddenHandle, 'UserData'), newIcon)
        set(hiddenHandle, 'Visible', 'on', 'Tag', 'demoPanels_play');
        set(playHandle, 'Visible', 'off', 'Tag', 'demoPanels_playHidden');
    elseif strcmp(newIcon, 'pause')
        set(playHandle, 'CData', playIcons.pause, 'UserData', 'pause', 'TooltipString', 'Pause (space bar)');
    else
        set(playHandle, 'CData', playIcons.play, 'UserData', 'play', 'TooltipString', 'Play (space bar)');
    end
    drawnow;
end
end % Ends fcn_INTERNAL_updateControls

%% fcn_INTERNAL_timesText
function timesText = fcn_INTERNAL_timesText(value)
% A speed or a zoom as text: 1.0x, 2.0x, 0.25x, 0.33x, 1.5x
if abs(value - round(value)) < 1E-9
    timesText = sprintf('%.1fx', value);
else
    timesText = sprintf('%.2gx', value);
end
end % Ends fcn_INTERNAL_timesText
