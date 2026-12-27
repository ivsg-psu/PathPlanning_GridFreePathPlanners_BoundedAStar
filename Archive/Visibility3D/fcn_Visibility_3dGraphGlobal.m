function vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, dt, varargin)
% fcn_Visibility_3dGraphGlobal
%
% Forms the 3D visibility graph, the edges of which connect nodes that are
% connected by straight, collision-free path segments. This leverages the
% Moller-Trumbore algorithm to check potential graph edges for
% intersections with the 3D obstacles. The visibility graph can also take
% in a speed limit, which in the case of XYT rather than XYZ is useful for
% pruning edges that would go backwards in time or traverse too much
% distance in too short of a time
%
% FORMAT:
% vgraph = fcn_Visibility_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes, dt, (figNum))
%
% INPUTS:
%
%    verts: matrix of all obstacle vertices in the polytope field.  Each row should be a point, and each column is x, y, and z or T
%
%    start: the start point vector (x,y,t)
%
%    finish: the finish point matrix of all valid finishes where each row is a single finish point vector (x,y,t)
%
%     all_surfels: a matrix with all triangular surface elements (surfels) from all timespace polytopes
%     there is one row for each surfel
%     each row has 9 columns representing the x,y,t coordinates of each point of the triangle ordered
%     x1 y1 t1 x2 y2 t2 x3 y3 t3
%
%    speed_limit: a double representing the speed limit for timespace.  Visibilty graph edges
%       violating this speed limit in distance (x y combined) over time (z or t axis) will be discarded
%       running without a speed limit creates an XYZ visibility graph rather than XYT where traversal is possible
%       backwards in time i.e. decreasing in z
%
%    time_space_polytopes: a structure representing polytope obstacles in
%    time-space with fields:
%       vertices -
%       flats -
%       sides -
%       dense_vertices -
%
%    dt: a double representing the length of time step (no longer used; kept so
%       that existing calls work)
%
%    (optional inputs)
%
%   figNum: a figure number to plot results. If set to -1, skips any
%       input checking or debugging, no figures will be generated, and sets
%       up code to maximize speed. As well, if given, this forces the
%       variable types to be displayed as output and as well makes the input
%       check process verbose
%
%
% OUTPUTS:
%
%   vgraph: the visibility graph as an nxn matrix where n is the number of points (nodes) in the map.
%       A 1 is in position i,j if point j is visible from point i.  0 otherwise.
%
% DEPENDENCIES:
%
% fcn_DebugTools_checkInputsToFunctions
% fcn_Visibility_3dEdgesThroughObstacles
% TriangleRayIntersection
%
% Also, surfels can be created from polytopes using fcn_BoundedAStar_makeTriangularSurfelsFromFacets and
% vertices can be interpolated in t using fcn_BoundedAStar_interpolatePolytopesInTime
%
% EXAMPLES:
%
% See the script: script_study_3d_polytope_multiple,
% script_test_fcn_Visibility_3dGraphGlobal
% for a full test suite.
%
% This function was written on summer 2023 by Steve Harnett
% Questions or comments? contact sjharnett@psu.edu

%
% REVISION HISTORY:
%
% As: fcn_visibility_graph_3d_global
% 2023, summer by Steve Harnett
% -- first write of function
%
% As: fcn_Visibility_3dGraphGlobal
% 2025_07_17 - K. Hayes, kxh1031@psu.edu
% -- copied to new function from fcn_visibility_graph_3d_global to follow
%    library convention
% 2025_07_31 - K. Hayes
% -- updated format and function header
% -- added input and debug capabilities
% 2025_08_04 - K. Hayes
% -- moving debug plotting into function
% 2025_11_05 - S. Brennan, sbrennan@psu.edu
% -- updated this revision history to show naming
% -- updated variable naming for clarity
%    % * From e (???) to ith_edge
%    % * From fig_num to figNum
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B008: some free edges were blocked, because the tolerance for
%   % "the ray only touches a vertex" was smaller than the rounding error
% - Fixed bug B011: stopped with an error when time_space_polytopes was empty,
%   % as fcn_Visibility_3dGraphAddPoints calls it
% - Fixed bug B013: an edge could enter an obstacle through a corner, and
%   % points at times between the time steps gave an error. The check is now in
%   % fcn_Visibility_3dEdgesThroughObstacles
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Fixed bug B023: this function read MapGen's switches for input checks and
%   % debugging, not this repo's
% - Internal functions are named as in the IVSG template (fcn_INTERNAL_)
% - The plot formatting is given its axes, so it cannot change another figure
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Progress windows show only for large graphs, and never in fast mode or in
%   % hidden runs. The graph did not change



% TO DO:
% -- elaborate on time_space_polytopes and dt variables in function header
% -- add input checking for more variables

%% Debugging and Input checks
% Check if flag_max_speed set. This occurs if the figNum variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.
MAX_NARGIN = 8; % The largest Number of argument inputs to the function
flag_max_speed = 0;
if (nargin==MAX_NARGIN && isequal(varargin{end},-1))
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
    flag_max_speed = 1;
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; %     % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS");
    MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG);
        flag_check_inputs  = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS);
    end
end

% flag_do_debug = 1;

if flag_do_debug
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
        % Are there the right number of inputs?
        narginchk(7,MAX_NARGIN);

        % Check the start input, make sure it has 3 columns
        % fcn_DebugTools_checkInputsToFunctions(...
        %     start, '3column_of_numbers');

        % Check the finish input, make sure it has 3 columns
        % fcn_DebugTools_checkInputsToFunctions(...
        %     finish, '3column_of_numbers');

        % Check the all_surfels input, make sure it has 9 columns
        fcn_DebugTools_checkInputsToFunctions(...
            all_surfels, '9column_of_numbers');

    end
end

% Does user want to show the plots?
flag_do_plots = 0; % Default is to NOT show plots
if (0==flag_max_speed) && (MAX_NARGIN == nargin)
    temp = varargin{end};
    if ~isempty(temp) % Did the user NOT give an empty figure number?
        figNum = temp;
        figure(figNum);
        flag_do_plots = 1;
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
%See: http://patorjk.com/software/taag/#p=display&f=Big&t=Main
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§

all_pts = [verts; start; finish];
num_pts = size(all_pts,1); % number of rows
all_pts_idx = 1:1:num_pts; % array of all possible pt idx
all_pts = [all_pts all_pts_idx']; % add pt ID column to all_pts
all_pt_combos = nchoosek(all_pts_idx,2); % each row of this matrix is a combination of 2 point idxs

% need to form all possible rays starting at one point and ending at another
all_ray_starts = all_pts(all_pt_combos(:,1),:); % take all cols of all_pts at the row provided by the first col of all combos
all_ray_ends = all_pts(all_pt_combos(:,2),:); % take all cols of all_pts at the row provided by the second col of all combos
all_ray_dirs = all_ray_ends - all_ray_starts; % TriangleRayIntersection takes a ray direction which is end minus beginning
num_rays = size(all_ray_starts,1);


% need to form all possible combinations of a ray to check and a surfel it may collide with
num_surfels = size(all_surfels,1);
all_ray_idx = 1:1:num_rays;
all_surfel_idx = 1:1:num_surfels;
all_surfel_ray_combos = table2array(combinations(all_ray_idx,all_surfel_idx));
% this means each ray and each surfel will appear more than once
all_ray_starts_repeated = all_ray_starts(all_surfel_ray_combos(:,1),:);
all_ray_ends_repeated = all_ray_ends(all_surfel_ray_combos(:,1),:);
all_ray_dirs_repeated = all_ray_dirs(all_surfel_ray_combos(:,1),:);
all_surfels_repeated = all_surfels(all_surfel_ray_combos(:,2),:);
% now we can do the vectorized call to TriangleRayIntersection to check all rays against each surfel
[intersects, ts, us, vs, xcoors] = TriangleRayIntersection (all_ray_starts_repeated(:,1:3), all_ray_dirs_repeated(:,1:3), all_surfels_repeated(:,1:3),all_surfels_repeated(:,4:6),all_surfels_repeated(:,7:9),'lineType','segment','border','normal');

% Rounding errors grow with the size of the coordinates, so the tolerance does too
vertexTolerance = 1e-9*max(1,max(abs(all_pts(:,1:3)),[],'all'));

vgraph = ones(num_pts); % initialize vgraph as ones, remove edges when intersection occurs
intersects_idx = find(intersects);
Nintersects = length(intersects_idx);
% Show how far along it is only when that takes long, never in fast mode, and
% hidden when MATLAB runs without its desktop
flag_show_progress = (0==flag_max_speed) && (Nintersects>5000 || num_pts>200);
waitBarVisible = 'off';
if usejava('desktop')
    waitBarVisible = 'on';
end
if flag_show_progress
    h_waitBar = waitbar(0, 'Processing intersections...','Visible',waitBarVisible);
end
updateInterval = ceil(Nintersects/100);
nextUpdate = updateInterval;
for kth_intersection = 1:1:Nintersects
    if flag_show_progress && kth_intersection>nextUpdate
        waitbar(kth_intersection / Nintersects, h_waitBar, sprintf('Processing edge %d of %d...', kth_intersection, Nintersects));
        nextUpdate = nextUpdate + updateInterval;
    end
    i = intersects_idx(kth_intersection);
    % if the intersection occured at a node that implies that the end of the ray
    % touched a plane segment, rather than the ray passing through the plane
    intersect_x = xcoors(i,1);
    intersect_y = xcoors(i,2);
    intersect_t = xcoors(i,3);
    verts_x = all_pts(:,1);
    verts_y = all_pts(:,2);
    verts_t = all_pts(:,3);
    % thus if one intersection location minus vertex location is approximately zero, the intersection is at a vertex and should not count
    diff_intersect_and_verts = abs([verts_x - intersect_x, verts_y - intersect_y, verts_t - intersect_t]);
    total_diffs = sum(diff_intersect_and_verts,2);
    small_diffs_bool = total_diffs < vertexTolerance; % closer than this, the intersection is at the vertex
    % if an intersection occurred and was not at a vertex, we want to set the ray start to ray end and ray end to ray start as 0 in the vgraph (invalid for traversal)
    if sum(small_diffs_bool) == 0
        % plot3([all_ray_starts_repeated(i,1), all_ray_ends_repeated(i,1)],[all_ray_starts_repeated(i,2), all_ray_ends_repeated(i,2)],[all_ray_starts_repeated(i,3), all_ray_ends_repeated(i,3)],'Color',[1 0 0],'LineWidth',1)
        % plot3(rmmissing(xcoors(i,1)),rmmissing(xcoors(i,2)),rmmissing(xcoors(i,3)),'cx','MarkerSize',10)
        start_id = all_ray_starts_repeated(i,4);
        end_id = all_ray_ends_repeated(i,4);
        vgraph(start_id,end_id) = 0;
        vgraph(end_id,start_id) = 0;
    end
end
if flag_show_progress
    close(h_waitBar);
end

%% discard rays too high in velocity using all pts array
all_delta_ts = (-all_pts(:,3) + (all_pts(:,3))');
% run is change in total length regardless of x or y
all_delta_xs = (all_pts(:,1) - (all_pts(:,1))');
all_delta_ys = (all_pts(:,2) - (all_pts(:,2))');
all_delta_dist = (all_delta_xs.^2 + all_delta_ys.^2).^0.5;
all_slopes = all_delta_ts./all_delta_dist; % slope above the horizontal plane is time/dist or 1/speed

speed_violation_idx = find(all_slopes <= 1/speed_limit ); % find where slope (1/speed) violates the speed limit
if flag_show_progress
    h_waitBar = waitbar(0, 'Processing edges for speed violations...','Visible',waitBarVisible);
end
Nviolations = length(speed_violation_idx);
updateInterval = ceil(Nviolations/100);
nextUpdate = updateInterval;

for lth_edge = 1:1:Nviolations

    if flag_show_progress && lth_edge>nextUpdate
        waitbar(lth_edge / Nviolations, h_waitBar, sprintf('Processing edge %d of %d...', lth_edge, Nviolations));
        nextUpdate = nextUpdate + updateInterval;
    end


    i = speed_violation_idx(lth_edge);
    % remove rays that violate the speed limit.  notice this is directional because if beg to term violates speed limit, term to beg may not
    [beg,term] = ind2sub(size(all_slopes),i);
    % plot3([all_pts(beg,1), all_pts(term,1)],[all_pts(beg,2), all_pts(term,2)],[all_pts(beg,3), all_pts(term,3)],'k','LineWidth',2)
    start_id = all_pts(beg,4);
    end_id = all_pts(term,4);
    vgraph(start_id,end_id) = 0;
end
if flag_show_progress
    close(h_waitBar);
end

%% discard edges that go through the inside of an obstacle
% So far, an edge was removed only where it crosses a surface away from the
% vertices. An edge can also be inside while it meets the surface only at
% vertices. Without polytopes, this check is skipped.
if ~isempty(time_space_polytopes)
    [from, to] = find(vgraph);
    is_edge = from~=to;
    from = from(is_edge);
    to = to(is_edge);
    is_through = fcn_Visibility_3dEdgesThroughObstacles(all_pts(from,1:3), all_pts(to,1:3), all_surfels, time_space_polytopes, FigNum=-1);
    vgraph(sub2ind(size(vgraph),from(is_through),to(is_through))) = 0;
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

if flag_do_plots
    axesHandle = gca(figure(figNum)); % the axes in this figure
    hold on
    % Plot timespace polytopes
    for i = 1:size(all_surfels,1)
        fill3([all_surfels(i,1) all_surfels(i,4) all_surfels(i,7)], [all_surfels(i,2) all_surfels(i,5) all_surfels(i,8)], [all_surfels(i,3) all_surfels(i,6) all_surfels(i,9)],rand(1,3),'FaceAlpha',0.3);
    end

    % Plot 3d vgraph
    for i = 1:size(vgraph,1)
        for j = 1:size(vgraph,1)
            if vgraph(i,j) == 1
                plot3([all_pts(i,1),all_pts(j,1)],[all_pts(i,2),all_pts(j,2)],[all_pts(i,3),all_pts(j,3)],'-g')
            end
        end
    end
    fcn_INTERNAL_formatTimespacePlot(axesHandle);
    view(3)
end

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

function fcn_INTERNAL_formatTimespacePlot(axesHandle)
% define figure properties
% opts.width      = 8.8;
% opts.height     = 6;
% opts.fontType   = 'Times New Roman';
% opts.fontSize   = 14;
% fig = gcf;
% % scaling
% fig.Units               = 'centimeters';
% fig.Position(3)         = opts.width;
% fig.Position(4)         = opts.height;

% % set text properties
% set(fig.Children, ...
%     'FontName',     'Times New Roman', ...
%     'FontSize',     14);

% remove unnecessary white space
set(axesHandle,'LooseInset',max(get(axesHandle,'TightInset'), 0.02))
xlabel(axesHandle,'x [km]')
ylabel(axesHandle,'y [km]')
zlabel(axesHandle,'t [min]')
view(axesHandle,[36 30])
end % Ends fcn_INTERNAL_formatTimespacePlot
