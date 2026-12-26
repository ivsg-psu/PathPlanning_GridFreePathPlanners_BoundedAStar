function iconImage = fcn_BoundedAStar_demoIcon(iconName, options)
% fcn_BoundedAStar_demoIcon
% Draws one of the demo controls' icons as a small picture, for a
% button's CData: play, pause, the step and panel arrows, minus, plus,
% close, start over, a check mark, and the run arrow. Icons are drawn by
% this code, not taken from a font, so they have the same shape and size
% on every computer (Sean, Templates Q046). Each icon's shape follows the
% standard media symbols (Sean's table, Templates T003): a step symbol is
% small and a panel symbol large, so the two are plainly different.
%
% This is the one list of the demo icons: fcn_BoundedAStar_demoPanels and
% fcn_BoundedAStar_demoMenu both draw theirs here. Another repo copies it
% renamed fcn_<Repo>_demoIcon, as for those two.
%
% FORMAT:
%
%       iconImage = fcn_BoundedAStar_demoIcon(iconName, ...
%           (SizePixels=sizePixels), (Color=color), ...
%           (BackgroundColor=backgroundColor), (FigNum=figNum))
%
%      Optional inputs are given as Name=Value pairs after the required
%      input, in any order. Any option not given takes its default.
%
% INPUTS:
%
%      iconName: one of 'play', 'pause', 'stepBack', 'stepForward',
%      'panelBack', 'panelForward', 'minus', 'plus', 'close', 'startOver',
%      'check', 'run', 'blank' (the background only).
%
%     (OPTIONAL INPUTS, given as Name=Value pairs)
%
%      SizePixels: the icon's width and height in pixels. Default is 24.
%
%      Color: the icon's colour, [R G B] from 0 to 1. Default is dark grey
%      [0.17 0.17 0.17].
%
%      BackgroundColor: the colour around the icon (the button's own
%      colour), [R G B] from 0 to 1. The icon's edges are blended into it,
%      so they look smooth. Default is [0.96 0.96 0.96].
%
%      FigNum: a figure number to show the icon in, large, for checking
%      its shape. Default is [] (no figure). If set to -1, skips any input
%      checking or debugging.
%
% OUTPUTS:
%
%      iconImage: a SizePixels x SizePixels x 3 array of colours from 0 to
%      1, ready for a button's CData.
%
% DEPENDENCIES:
%
%      (none outside base MATLAB)
%
% EXAMPLES:
%
%       % A 24-pixel play triangle on a button
%       iconImage = fcn_BoundedAStar_demoIcon('play', SizePixels=24);
%       uicontrol('Style','pushbutton', 'CData',iconImage, 'Position',[20 20 40 40]);
%
%       See the script:
%       script_test_fcn_BoundedAStar_demoIcon for a full test suite.
%
% This function was written on 2026_12_16 by S. Brennan
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
%
% 2026_12_16 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code: drawn icons for the demo navigator's control strip
%   % (layout L3) and the demo menu (layout M2), Templates W034, D027, D028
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


% Declare the inputs. This block only names the inputs and sets the
% option defaults: it has no class, size, or validator checks, so it
% adds little time to each call. The real input checks are in the
% gated section below, which can be skipped with FigNum=-1 or with
% the MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS environment variable.
arguments
    iconName
    options.SizePixels = 24                       % Width and height in pixels
    options.Color = [0.17 0.17 0.17]              % The icon's colour
    options.BackgroundColor = [0.96 0.96 0.96]    % The colour around the icon
    options.FigNum = []                           % Figure to show it in; [] for none, -1 for fast mode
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
iconNames = {'play','pause','stepBack','stepForward','panelBack','panelForward', ...
    'minus','plus','close','startOver','check','run','blank'};
if 0==flag_max_speed
    if flag_check_inputs
        if ~(ischar(iconName) || isstring(iconName)) || ~any(strcmp(char(iconName), iconNames))
            error('BoundedAStar:demoIcon:badName','iconName must be one of: %s.', strjoin(iconNames, ', '));
        end
        if ~isnumeric(options.SizePixels) || ~isscalar(options.SizePixels) || options.SizePixels<4 || options.SizePixels~=round(options.SizePixels)
            error('BoundedAStar:demoIcon:badOption','The SizePixels option must be a whole number, 4 or more.');
        end
        if ~isnumeric(options.Color) || numel(options.Color)~=3 || any(options.Color<0 | options.Color>1)
            error('BoundedAStar:demoIcon:badOption','The Color option must be [R G B], each from 0 to 1.');
        end
        if ~isnumeric(options.BackgroundColor) || numel(options.BackgroundColor)~=3 || any(options.BackgroundColor<0 | options.BackgroundColor>1)
            error('BoundedAStar:demoIcon:badOption','The BackgroundColor option must be [R G B], each from 0 to 1.');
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

% The icon's shapes, as polygons in a unit square (x to the right, y up)
shapes = fcn_INTERNAL_shapes(char(iconName));

% How much of each pixel each shape covers: each pixel is sampled at 4 x 4
% points, so edges blend smoothly into the background
numPixels = options.SizePixels;
samplesPerPixel = 4;
numSamples = numPixels*samplesPerPixel;
sampleCenters = ((1:numSamples) - 0.5)/numSamples;
[sampleX, sampleY] = meshgrid(sampleCenters, 1 - sampleCenters); % row 1 is the top
isCovered = false(numSamples, numSamples);
for ith_shape = 1:numel(shapes)
    isCovered = isCovered | inpolygon(sampleX, sampleY, shapes{ith_shape}(:,1), shapes{ith_shape}(:,2));
end
coverage = reshape(mean(mean(reshape(double(isCovered), samplesPerPixel, numPixels, samplesPerPixel, numPixels), 1), 3), numPixels, numPixels);

% Blend the icon's colour into the background by coverage
iconImage = zeros(numPixels, numPixels, 3);
for ith_channel = 1:3
    iconImage(:,:,ith_channel) = options.BackgroundColor(ith_channel)*(1 - coverage) + options.Color(ith_channel)*coverage;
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
flag_do_plots = ~isempty(options.FigNum) && ~isequal(options.FigNum,-1);
if flag_do_plots
    figHandle = figure(options.FigNum);
    clf(figHandle);
    axesHandle = axes(figHandle);
    image(axesHandle, iconImage);
    axis(axesHandle, 'image');
    title(axesHandle, sprintf('%s, %.0f pixels', char(iconName), numPixels), 'Interpreter', 'none');
end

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

%% fcn_INTERNAL_shapes
function shapes = fcn_INTERNAL_shapes(iconName)
% EDIT HERE: the icons. Each is a list of polygons (N x 2, x to the right
% and y up, in a unit square). A step symbol fills only the middle of its
% square, so it looks small beside a panel symbol of the same size.
switch iconName
    case {'play', 'run'}
        shapes = {[0.27 0.14; 0.27 0.86; 0.86 0.5]};
    case 'pause'
        % Two thin bars (Sean, T003: the text bars were too wide)
        shapes = {fcn_INTERNAL_box(0.30, 0.16, 0.12, 0.68), fcn_INTERNAL_box(0.58, 0.16, 0.12, 0.68)};
    case 'stepBack'
        % Small: a left triangle, then a bar on its right
        shapes = {[0.62 0.32; 0.62 0.68; 0.34 0.5], fcn_INTERNAL_box(0.64, 0.32, 0.07, 0.36)};
    case 'stepForward'
        % Small: a bar, then a right triangle
        shapes = {fcn_INTERNAL_box(0.29, 0.32, 0.07, 0.36), [0.38 0.32; 0.38 0.68; 0.66 0.5]};
    case 'panelBack'
        % Large: a bar on the left, then a left triangle
        shapes = {fcn_INTERNAL_box(0.12, 0.12, 0.11, 0.76), [0.88 0.12; 0.88 0.88; 0.26 0.5]};
    case 'panelForward'
        % Large: a right triangle, then a bar on its right
        shapes = {[0.12 0.12; 0.12 0.88; 0.74 0.5], fcn_INTERNAL_box(0.77, 0.12, 0.11, 0.76)};
    case 'minus'
        shapes = {fcn_INTERNAL_box(0.18, 0.41, 0.64, 0.18)};
    case 'plus'
        shapes = {fcn_INTERNAL_box(0.18, 0.41, 0.64, 0.18), fcn_INTERNAL_box(0.41, 0.18, 0.18, 0.64)};
    case 'close'
        % A bold cross: two thick bars along the diagonals
        shapes = {fcn_INTERNAL_bar([0.18 0.18], [0.82 0.82], 0.17), fcn_INTERNAL_bar([0.18 0.82], [0.82 0.18], 0.17)};
    case 'startOver'
        % The circle-arrow symbol: most of a ring, run clockwise from 330
        % degrees round to 60 degrees, with an arrowhead at 60 degrees
        % pointing on clockwise, into the gap
        startAngle = 60; endAngle = 330; % degrees, anticlockwise from the right
        angles = linspace(startAngle, endAngle, 60)*pi/180;
        outerRadius = 0.36; innerRadius = 0.23;
        ring = [0.5 + outerRadius*cos(angles'), 0.5 + outerRadius*sin(angles'); ...
            flipud([0.5 + innerRadius*cos(angles'), 0.5 + innerRadius*sin(angles')])];
        tipAngle = startAngle*pi/180;
        middleRadius = (outerRadius + innerRadius)/2;
        baseCenter = [0.5 + middleRadius*cos(tipAngle), 0.5 + middleRadius*sin(tipAngle)];
        radialDirection = [cos(tipAngle) sin(tipAngle)];
        tangentDirection = [sin(tipAngle) -cos(tipAngle)]; % clockwise, so the head points the way the ring runs from its end
        arrowHead = [baseCenter + 0.17*radialDirection; baseCenter - 0.17*radialDirection; baseCenter + 0.2*tangentDirection];
        shapes = {ring, arrowHead};
    case 'check'
        % A thick check mark
        shapes = {fcn_INTERNAL_bar([0.16 0.52], [0.40 0.26], 0.16), fcn_INTERNAL_bar([0.36 0.27], [0.86 0.80], 0.16)};
    case 'blank'
        shapes = {};
end
end % Ends fcn_INTERNAL_shapes

%% fcn_INTERNAL_box
function corners = fcn_INTERNAL_box(left, bottom, width, height)
% A rectangle's corners
corners = [left bottom; left+width bottom; left+width bottom+height; left bottom+height];
end % Ends fcn_INTERNAL_box

%% fcn_INTERNAL_bar
function corners = fcn_INTERNAL_bar(startXY, endXY, thickness)
% A bar of the given thickness from one point to another
alongDirection = (endXY - startXY)/norm(endXY - startXY);
sideOffset = [-alongDirection(2) alongDirection(1)]*thickness/2;
corners = [startXY + sideOffset; endXY + sideOffset; endXY - sideOffset; startXY - sideOffset];
end % Ends fcn_INTERNAL_bar
