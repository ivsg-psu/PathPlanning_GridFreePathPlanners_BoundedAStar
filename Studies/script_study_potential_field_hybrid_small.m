% script_study_potential_field_hybrid_small
% a basic test of a 3D path planning scenario in timespace
% there is are three basic manually defined polytopes between the start and the goal that the planner routes around

% REVISION HISTORY:
% 2025_10_06 - S. Brennan
% -- removed addpath calls
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Replaced the deprecated fcn_visibility_graph_3d_global with
%   % fcn_Visibility_3dGraphGlobal (bug B014)
% 2026_12_24 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Replaced the deprecated fcn_algorithm_Astar3d with
%   % fcn_BoundedAStar_Astar3d (bug B015), and added the cost graph it needs
% - Internal functions are named as in the IVSG template (fcn_INTERNAL_)
% - Calls the current functions instead of deprecated ones
% 2026_12_25 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Moved to Studies and renamed from script_test_potential_field_hybrid_small,
%   % since it is a study, not the test of a function
% 2026_12_26 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Calls the graph planners by their new names (IVSG template)
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the VGraph library, where this function lives now:
%   % * fcn_VGraph_3dGraphGlobal (it does not need the time step dt)
% - Uses the Timespace library, where the functions for moving obstacles and for
%   % adding points to routes live now (fcn_Timespace_)
% - The animation, if switched on, is saved as script_study_potential_field_hybrid_small.gif in
%   % the current folder, and replaces the one of an earlier run

% clear; close all; clc
% addpath 'C:\Users\sjhar\OneDrive\Desktop\TriangleRayIntersection'
% addpath 'C:\Users\sjhar\OneDrive\Desktop\gif\gif'
% addpath 'C:\Users\sjhar\Desktop\TriangleRayIntersection'
% addpath 'C:\Users\sjhar\Desktop\gif\gif'

tic

flag_do_plot = 1;
flag_do_slow_plot = 0;
flag_do_animation = 0;

%% manually define three polytopes
verts = [1 1 0 1; 1.5 2 0 2; 2 1 0 3; 2 2 20 1; 2.5 3 20 2; 3 2 20 3;1 1 30 1; 1.5 2 30 2; 2 1 30 3]; % a line that translates its length in x over the course of 20 seconds
time_space_polytopes(1).vertices = verts;
verts = [1 1 0 1; 1 3 0 2; 1.25 4 0 3; 1 2 20 1; 1 4 20 2; 1.25 5 20 3;1 1 30 1; 1 3 30 2; 1.25 4 30 3]; % a line that translates its length in x over the course of 20 seconds
time_space_polytopes(2).vertices = verts;
verts = [2 4 0 1; 2 5 0 2; 2.5 5 0 3; 2 6 20 1; 2 7 20 2; 2.5 7 20 3; 2 4 30 1; 2 5 30 2; 2.5 5 30 3]; % a line that translates its length in x over the course of 20 seconds
time_space_polytopes(3).vertices = verts;

%% turn polytopes from vertices into facets
time_space_polytopes = fcn_Timespace_makeFacetsFromVerts(time_space_polytopes);

%% turn polytopes into triangular surfels for intersection checking
all_surfels = fcn_Timespace_makeSurfelsFromFacets(time_space_polytopes);
if flag_do_plot
    figure; hold on; box on; title('triangular surfels of polytopes in timespace')
    fig = gcf;
    for i = 1:size(all_surfels,1)
        fill3([all_surfels(i,1) all_surfels(i,4) all_surfels(i,7)], [all_surfels(i,2) all_surfels(i,5) all_surfels(i,8)], [all_surfels(i,3) all_surfels(i,6) all_surfels(i,9)],rand(1,3),'FaceAlpha',0.3);
    end
    fcn_INTERNAL_formatTimespacePlot();
end

%% manually define start and finish
start = [2.5 7 0];
% finish = [1.5*ones(6,1) -1*ones(6,1) (21:2:31)']; % multiple time static finish
finish = [1.5 -1 21; 2 -1 31]; % moving finish
dt = 1;
finish = fcn_Timespace_interpolateRouteInTime(finish,dt);
num_finish_pts = size(finish,1);
starts = [2*ones(num_finish_pts,1) 2*ones(num_finish_pts,1) zeros(num_finish_pts,1)];

%% interpolate polytopes in time
[verts, time_space_polytopes] = fcn_Timespace_interpolatePolytopesInTime(time_space_polytopes,dt);

%% make all_pts matrix
verts = verts(:,1:3);
all_pts = [verts; start; finish];
num_verts = size(verts,1);
num_pts = size(all_pts,1);
all_pts_idx = 1:1:num_pts; % array of all possible pt idx
all_pts = [all_pts all_pts_idx']; % add pt ID column to all_pts

num_starts = size(start,1);
num_finishes = size(finish,1);

if flag_do_plot
    figure; hold on; box on; title('all vertices and start and finish')
    fcn_INTERNAL_formatTimespacePlot();
    plot3(start(1),start(2),start(3),'gx');
    plot3(finish(:,1),finish(:,2),finish(:,3),'rx');
    plot3(verts(:,1),verts(:,2),verts(:,3),'cx')
end
verts_with_ids = all_pts(1:num_verts,:);
start_with_ids = all_pts(num_verts+1:num_verts+num_starts,:);
finish_with_ids = all_pts(num_verts+num_starts+1:num_verts+num_starts+num_finishes,:);

%% make vgraph
speed_limit = 1/1.25;
vgraph = fcn_VGraph_3dGraphGlobal(verts, start, finish, all_surfels, speed_limit, time_space_polytopes);

%% make cgraph
% x-y distance is the cost that the planner itself used when this script was written
mode = "xy spatial only";
[cgraph, hvec] = fcn_BoundedAStar_generateCostGraph(verts_with_ids, start_with_ids, finish_with_ids, mode);

%% plan route
[cost, route] = fcn_BoundedAStar_planPathOnGraph3D(vgraph, cgraph, hvec, verts_with_ids, start_with_ids, finish_with_ids);
% route metrics follow
total_time = max(route(:,3));
route_x = route(:,1);
route_y = route(:,2);
route_t = route(:,3);
lengths = diff([route_x(:) route_y(:)]);
total_length = sum(sqrt(sum(lengths.*lengths,2)));
lengths_3d = diff([route_x(:) route_y(:) route_t(:)]);
total_length_3d = sum(sqrt(sum(lengths_3d.*lengths_3d,2)));
metrics_title = sprintf('route duration [s]: %.3f \n route length [m]: %.3f \n route length 3D: %.3f',total_time,total_length,total_length_3d);
title(metrics_title);

%% plot path on surfels
if flag_do_plot
    figure; hold on; box on; title(metrics_title);
    plot3(route(:,1),route(:,2),route(:,3),'-b','LineWidth',3);
    fig = gcf;
    for i = 1:size(all_surfels,1)
        X = [all_surfels(i,1), all_surfels(i,4), all_surfels(i,7)];
        Y = [all_surfels(i,2), all_surfels(i,5), all_surfels(i,8)];
        Z = [all_surfels(i,3), all_surfels(i,6), all_surfels(i,9)];
        fill3(X,Y,Z,rand(3,1),'FaceAlpha',0.3);
    end
    plot3(start(1),start(2),start(3),'gx');
    plot3(finish(:,1),finish(:,2),finish(:,3),'rx');
    fcn_INTERNAL_formatTimespacePlot();
    % vectors going up
    % [startx,starty] = meshgrid(0:0.1:1, 0:0.1:1);
    % startz = zeros(11,11);
    % u = ones(11,11)*0;v = ones(11,11)*1;w = ones(11,11)*0;
    % quiver3(startx,starty,startz,u,v,w)
    % source
    [startx,starty] = meshgrid(1:0.2:3, -2:0.2:8);
    startz = zeros(size(startx,1),size(startx,2));
    u = (startx-2.2);
    v = (starty-3);
    w = startz*0;
    quiver3(startx,starty,startz,u,v,w)
    xlim([1 3]);ylim([-2 8]);
    % sink
    % [startx,starty] = meshgrid(0.3:0.05:0.5, 0.3:0.05:0.5);
    % startz = zeros(5,5);
    % u = -(startx-0.4);
    % v = -(starty-0.4);
    % w = startz*0;
    % quiver3(startx,starty,startz,u,v,w)
end

%% vgraph plot
if flag_do_slow_plot
    figure; hold on; box on; title('visibility graph');
    fcn_INTERNAL_formatTimespacePlot();
    % start with surfels plot
    for i = 1:size(all_surfels,1)
        X = [all_surfels(i,1), all_surfels(i,4), all_surfels(i,7)];
        Y = [all_surfels(i,2), all_surfels(i,5), all_surfels(i,8)];
        Z = [all_surfels(i,3), all_surfels(i,6), all_surfels(i,9)];
        fill3(X,Y,Z,rand(3,1),'FaceAlpha',0.3);
    end
    plot3(start(1),start(2),start(3),'gx');
    plot3(finish(:,1),finish(:,2),finish(:,3),'rx');
    for beg = 1:size(vgraph,1)
        example_vgraph_row = vgraph(beg,:);
        for term = 1:1:length(example_vgraph_row)
            if example_vgraph_row(term)
                color = 'g';
            else
                color = 'r';
            end
            plot3([all_pts(beg,1), all_pts(term,1)],[all_pts(beg,2), all_pts(term,2)],[all_pts(beg,3), all_pts(term,3)],color,'LineWidth',2)
        end
        view([1 0 0])
    end
end

%% example of speed limit inforcement
if flag_do_plot
    my_title = sprintf('example of speed limit enforcement,\n speed limit %0.1f m/s',speed_limit);
    figure; hold on; box on; title(my_title);
    fcn_INTERNAL_formatTimespacePlot();
    fill3(verts(1:3,1),verts(1:3,2),verts(1:3,3),'b','FaceAlpha',0.3);
    fill3(verts([1,3,4],1),verts([1,3,4],2),verts([1,3,4],3),'b','FaceAlpha',0.3);
    beg = 20;
    example_vgraph_row = vgraph(beg,:);
    cone_apex = [0 0 0];
    cone_apex = [all_pts(beg,1) all_pts(beg,2) all_pts(beg,3)];
    speed_lim_time_change = 3;
    speed_lim_dist_change = speed_limit*speed_lim_time_change;
    [X,Y,Z]=cylinder((0:0.2:1)*speed_lim_dist_change,1000);
    M=makehgtform('translate',cone_apex);
    h=surf(X,Y,speed_lim_time_change*Z,'Parent',hgtransform('Matrix',M),'LineStyle','none','FaceAlpha',0.3);
    for term = 1:1:length(example_vgraph_row)
        if example_vgraph_row(term)
            color = 'g';
        else
            color = 'k';
        end
        plot3([all_pts(beg,1), all_pts(term,1)],[all_pts(beg,2), all_pts(term,2)],[all_pts(beg,3), all_pts(term,3)],color,'LineWidth',2)
    end
    view([1 0 0])
end

route_dense = fcn_Timespace_interpolateRouteInTime(route,dt);
toc

if flag_do_animation
    fcn_Timespace_animatePathPlan(start, finish, time_space_polytopes, route_dense, dt, [1 3], [-2 8], FileName='script_study_potential_field_hybrid_small.gif', Overwrite=true);
end

function fcn_INTERNAL_formatTimespacePlot()
    % define figure properties
    opts.width      = 8;
    opts.height     = 6;
    opts.fontType   = 'Times';
    opts.fontSize   = 9;
    fig = gcf;
    % scaling
    fig.Units               = 'centimeters';
    fig.Position(3)         = opts.width;
    fig.Position(4)         = opts.height;

    % set text properties
    set(fig.Children, ...
        'FontName',     'Times', ...
        'FontSize',     9);

    % remove unnecessary white space
    set(gca,'LooseInset',max(get(gca,'TightInset'), 0.02))
    xlabel('x [m]')
    ylabel('y [m]')
    zlabel('t [s]')
    view([36 30])
end
