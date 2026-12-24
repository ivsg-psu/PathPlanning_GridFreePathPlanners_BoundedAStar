function isThrough = fcn_Visibility_3dEdgesThroughObstacles(edgeStarts, edgeEnds, allSurfels, timeSpacePolytopes, options)
% fcn_Visibility_3dEdgesThroughObstacles
%
% Finds the straight edges that have a part inside an obstacle in timespace
% (x, y, time). Touching an obstacle is allowed: at a corner, along a side.
%
% How: an edge can go in or out of an obstacle only where it meets the
% obstacle's surface. So each edge is cut at every place where it meets a
% surface, and the middle of each piece tells whether that piece is inside.
%
% FORMAT:
%
%    isThrough = fcn_Visibility_3dEdgesThroughObstacles(edgeStarts, edgeEnds, allSurfels, timeSpacePolytopes, (FigNum=figNum))
%
% INPUTS:
%
%    edgeStarts: Nx3 matrix, the start (x,y,t) of each edge
%
%    edgeEnds: Nx3 matrix, the end (x,y,t) of each edge
%
%    allSurfels: Mx9 matrix, the triangles of all obstacle surfaces, as made by
%       fcn_BoundedAStar_makeTriangularSurfelsFromFacets
%
%    timeSpacePolytopes: a structure array of the obstacles, with the field
%       vertices (columns x, y, t, vertex id). Each vertex moves in a straight
%       line between the times that are given
%
%    (optional inputs, Name=Value)
%
%    FigNum: a figure number to plot the edges: green is free, red goes
%       through. If empty (default), no figure. If -1, no figure and no input
%       checks, for speed
%
% OUTPUTS:
%
%    isThrough: Nx1 logical, true for each edge with a part inside an obstacle
%
% DEPENDENCIES:
%
%    TriangleRayIntersection
%
% EXAMPLES:
%
% See the script: script_test_fcn_Visibility_3dEdgesThroughObstacles
% for a full test suite.
%
% This function was written on 2026_12_23 by S. Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of function, for bugs B012 and B013

% TO DO:
%
% - (none)

arguments
    edgeStarts
    edgeEnds
    allSurfels
    timeSpacePolytopes
    options.FigNum = []
end

%% Debugging and Input checks
figNum = options.FigNum;
flag_max_speed = isequal(figNum,-1);
flag_do_debug = 0;
flag_check_inputs = ~flag_max_speed;
if ~flag_max_speed
    MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS");
    MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG = getenv("MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_DO_DEBUG);
        flag_check_inputs = str2double(MATLABFLAG_BOUNDEDASTAR_FLAG_CHECK_INPUTS);
    end
end
if flag_do_debug
    st = dbstack;
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
end

%% check input arguments?
if flag_check_inputs
    if ~isnumeric(edgeStarts) || size(edgeStarts,2)~=3
        error('BoundedAStar:Visibility3dEdgesThroughObstacles:edgeStarts','The edgeStarts input must have 3 columns of numbers.');
    end
    if ~isnumeric(edgeEnds) || ~isequal(size(edgeEnds),size(edgeStarts))
        error('BoundedAStar:Visibility3dEdgesThroughObstacles:edgeEnds','The edgeEnds input must be numbers of the same size as edgeStarts.');
    end
    if ~isnumeric(allSurfels) || size(allSurfels,2)~=9
        error('BoundedAStar:Visibility3dEdgesThroughObstacles:allSurfels','The allSurfels input must have 9 columns of numbers.');
    end
    if ~isstruct(timeSpacePolytopes) || ~isfield(timeSpacePolytopes,'vertices')
        error('BoundedAStar:Visibility3dEdgesThroughObstacles:timeSpacePolytopes','The timeSpacePolytopes input must be a structure with the field vertices.');
    end
end

flag_do_plots = ~flag_max_speed && ~isempty(figNum);

%% Main code
Nedges   = size(edgeStarts,1);
Nsurfels = size(allSurfels,1);
isThrough = false(Nedges,1);
directions = edgeEnds - edgeStarts;

% Rounding errors grow with the size of the coordinates, so the tolerance does too
tolerance = 1e-8*max([1; abs(edgeStarts(:)); abs(edgeEnds(:))]);

% Work on blocks of edges, so that the memory stays small on large maps
edgesPerBlock = max(1,floor(1e6/max(1,Nsurfels)));
for firstEdge = 1:edgesPerBlock:Nedges
    block = (firstEdge:min(firstEdge+edgesPerBlock-1,Nedges))';
    Nblock = length(block);

    % Where does each edge meet each triangle? As a portion of the edge, 0 to 1
    edgeOfPair   = repelem((1:Nblock)',Nsurfels,1);
    surfelOfPair = repmat((1:Nsurfels)',Nblock,1);
    starts  = edgeStarts(block(edgeOfPair),:);
    along   = directions(block(edgeOfPair),:);
    surfels = allSurfels(surfelOfPair,:);
    [hits, portions] = TriangleRayIntersection(starts, along, surfels(:,1:3), surfels(:,4:6), surfels(:,7:9), ...
        'lineType','segment','border','inclusive');

    % Cut each edge there, and at both ends; cuts are sorted by edge, then portion
    cuts = [edgeOfPair(hits), min(max(portions(hits),0),1)
        (1:Nblock)', zeros(Nblock,1)
        (1:Nblock)', ones(Nblock,1)];
    cuts = sortrows(cuts);

    % A piece lies between two cuts of the same edge. A piece shorter than the
    % tolerance is the same cut twice, but for rounding
    isPiece = cuts(1:end-1,1)==cuts(2:end,1);
    pieceEdge   = cuts([isPiece; false],1);
    pieceFrom   = cuts([isPiece; false],2);
    pieceTo     = cuts([false; isPiece],2);
    pieceLength = (pieceTo-pieceFrom).*vecnorm(directions(block(pieceEdge),:),2,2);
    isLong = pieceLength>tolerance;
    pieceEdge = pieceEdge(isLong);
    middles = edgeStarts(block(pieceEdge),:) + (pieceFrom(isLong)+pieceTo(isLong))/2.*directions(block(pieceEdge),:);

    isInside = fcn_INTERNAL_pointsInside(middles, timeSpacePolytopes, tolerance);
    isThrough(block(pieceEdge(isInside))) = true;
end

%% Plot the results (for debugging)?
if flag_do_plots
    fh = figure(figNum);
    ah = axes(fh);
    hold(ah,'on');
    for ith_surfel = 1:Nsurfels
        fill3(ah, allSurfels(ith_surfel,[1 4 7]), allSurfels(ith_surfel,[2 5 8]), allSurfels(ith_surfel,[3 6 9]), [0.7 0.7 1], 'FaceAlpha',0.3);
    end
    for ith_edge = 1:Nedges
        edgeColor = [0 0.6 0];
        if isThrough(ith_edge), edgeColor = [1 0 0]; end
        ends = [edgeStarts(ith_edge,:); edgeEnds(ith_edge,:)];
        plot3(ah, ends(:,1), ends(:,2), ends(:,3), '-', 'Color',edgeColor, 'LineWidth',2);
    end
    xlabel(ah,'x'); ylabel(ah,'y'); zlabel(ah,'t');
    title(ah,'Edges: green is free, red goes through an obstacle');
    view(ah,3);
end

if flag_do_debug
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
end

end % Ends main function

%% Functions follow

function isInside = fcn_INTERNAL_pointsInside(points, timeSpacePolytopes, tolerance)
% True for each point (x,y,t) that is inside an obstacle at its own time, by
% more than the tolerance
isInside = false(size(points,1),1);
for ith_poly = 1:length(timeSpacePolytopes)
    vertices = sortrows(timeSpacePolytopes(ith_poly).vertices,[4 3]); % by corner, then time
    times = unique(vertices(:,3));
    Ntimes = length(times);
    if Ntimes<2, continue, end % an obstacle that lasts no time has no inside
    xOfCorners = reshape(vertices(:,1),Ntimes,[]); % one column per corner
    yOfCorners = reshape(vertices(:,2),Ntimes,[]);

    here = find(points(:,3)>=times(1) & points(:,3)<=times(end));
    if isempty(here), continue, end
    x = points(here,1);
    y = points(here,2);

    % Where the corners are at the time of each point: one row per point
    cornersX = interp1(times,xOfCorners,points(here,3));
    cornersY = interp1(times,yOfCorners,points(here,3));
    cornersX = reshape(cornersX,length(here),[]); % interp1 turns a single row
    cornersY = reshape(cornersY,length(here),[]);

    % Count how many sides a line to the right of the point crosses: an odd
    % number means inside. Also find the distance to the nearest side
    isOdd = false(length(here),1);
    nearestSquared = inf(length(here),1);
    Ncorners = size(cornersX,2);
    for ith_side = 1:Ncorners
        jth_side = mod(ith_side,Ncorners)+1;
        x1 = cornersX(:,ith_side); y1 = cornersY(:,ith_side);
        x2 = cornersX(:,jth_side); y2 = cornersY(:,jth_side);
        crosses = (y1>y) ~= (y2>y);
        xThere = x1 + (y-y1)./(y2-y1).*(x2-x1);
        isOdd = xor(isOdd, crosses & x<xThere);

        sideSquared = max((x2-x1).^2 + (y2-y1).^2, realmin);
        portion = min(max(((x-x1).*(x2-x1) + (y-y1).*(y2-y1))./sideSquared,0),1);
        nearestSquared = min(nearestSquared, (x-x1-portion.*(x2-x1)).^2 + (y-y1-portion.*(y2-y1)).^2);
    end
    isInside(here) = isInside(here) | (isOdd & nearestSquared>tolerance^2);
end
end % Ends fcn_INTERNAL_pointsInside
