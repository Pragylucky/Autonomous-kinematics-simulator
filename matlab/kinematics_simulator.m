% =============================================================================
%  kinematics_simulator.m
%  Autonomous Systems & Kinematics Simulator — 3-DOF RRR Manipulator
%  MATLAB R2020b+  |  No Toolbox Dependencies (pure base MATLAB)
%
%  Run:  kinematics_simulator          → streaming animation
%        kinematics_simulator('demo')  → single static frame
%        kinematics_simulator('step')  → manual step-through
%
%  Architecture:
%    1. DHLink struct array  — encapsulates kinematic geometry per joint
%    2. fk_solve()           — vectorised FK; returns frame chain + EE pose
%    3. update_plot()        — real-time 3D stick-model update
%    4. print_dashboard()    — telemetry printout per frame
% =============================================================================

function kinematics_simulator(mode)

    if nargin < 1, mode = 'stream'; end

    %% ── 1. ROBOT DEFINITION  ─────────────────────────────────────────────────
    %
    %  Build DH parameter struct array.  Convention: T = Rz(θ)·Tz(d)·Tx(a)·Rx(α)
    %
    %  Fields per joint:
    %    name   — label string
    %    a      — link length      [m]
    %    alpha  — link twist       [rad]
    %    d      — link offset      [m]
    %    theta  — joint angle      [rad]  (time-varying for revolute joints)
    %    th_min / th_max — joint limits [rad]

    arm = build_arm();

    %% ── 2. FIGURE SETUP  ─────────────────────────────────────────────────────
    fig = figure('Name', 'Kinematics Simulator', ...
                 'Color', [0.08 0.08 0.12], ...
                 'Position', [100 100 1100 700]);

    % 3-D stick model panel
    ax3d = subplot(1,2,1, 'Parent', fig);
    configure_3d_axes(ax3d, arm);

    % Trajectory trail storage (last N EE positions)
    TRAIL_LEN = 80;
    trail_buf = zeros(3, TRAIL_LEN);   % preallocated ring buffer
    trail_idx = 1;

    % Plot handles (kept for update without replot)
    h_links  = plot3(ax3d, 0, 0, 0, 'w-',  'LineWidth', 3);
    h_joints = plot3(ax3d, 0, 0, 0, 'yo',  'MarkerSize', 10, 'MarkerFaceColor', [1 0.8 0]);
    h_ee     = plot3(ax3d, 0, 0, 0, 'g*',  'MarkerSize', 14, 'LineWidth', 2);
    h_trail  = plot3(ax3d, 0, 0, 0, '--',  'Color', [0.2 0.9 0.5 0.4], 'LineWidth', 1.5);
    h_base   = plot3(ax3d, 0, 0, 0, 'cs',  'MarkerSize', 12, 'MarkerFaceColor', [0 0.8 1]);

    % Frame labels
    for j = 1:numel(arm)
        h_jlbl(j) = text(ax3d, 0, 0, 0, arm(j).name, ...
                         'Color', [1 1 0.4], 'FontSize', 8, ...
                         'FontWeight', 'bold'); %#ok<AGROW>
    end
    h_eelbl = text(ax3d, 0, 0, 0, 'EE', 'Color', [0.3 1 0.5], ...
                   'FontSize', 9, 'FontWeight', 'bold');

    % Legend
    legend(ax3d, [h_links, h_joints, h_ee, h_trail, h_base], ...
           {'Links', 'Joints', 'End-Effector', 'EE Trail', 'Base'}, ...
           'TextColor', 'w', 'Color', [0.1 0.1 0.15], ...
           'Location', 'northeast', 'FontSize', 8);

    % Telemetry text panel (right subplot)
    ax_txt = subplot(1,2,2, 'Parent', fig);
    ax_txt.Visible = 'off';
    h_tele = text(ax_txt, 0.02, 0.97, '', ...
                  'Units', 'normalized', ...
                  'VerticalAlignment', 'top', ...
                  'FontName', 'Courier New', ...
                  'FontSize', 9.5, ...
                  'Color', [0.88 0.94 1.0], ...
                  'Interpreter', 'none');

    %% ── 3. SIMULATION LOOP  ─────────────────────────────────────────────────

    switch lower(mode)

        % ── Streaming animation (sinusoidal sweep) ─────────────────────────
        case 'stream'
            omega  = [0.8, 1.1, 0.6];   % Angular frequencies per joint
            amp    = [70, 50, 40];       % Amplitude in degrees
            offset = [0,  pi/3, pi/5];  % Phase offsets

            t      = 0;
            dt     = 0.05;              % 20 Hz update rate
            t_end  = 30.0;
            frame  = 0;

            tic;
            while ishandle(fig) && t < t_end
                % Sinusoidal joint trajectories
                theta_deg = amp .* sin(omega .* t + offset);
                arm = set_joint_angles(arm, theta_deg);

                % Forward kinematics
                [T_chain, ee_pos] = fk_solve(arm);

                % Update visualisation
                trail_buf(:, trail_idx) = ee_pos;
                trail_idx = mod(trail_idx, TRAIL_LEN) + 1;

                update_plot(ax3d, h_links, h_joints, h_ee, h_trail, h_base, ...
                            h_jlbl, h_eelbl, arm, T_chain, ee_pos, trail_buf);

                % Telemetry dashboard
                tele_str = build_telemetry(arm, T_chain, ee_pos, frame, t);
                set(h_tele, 'String', tele_str);

                drawnow limitrate;
                t = toc;
                frame = frame + 1;
            end

        % ── Single static demo frame ───────────────────────────────────────
        case 'demo'
            theta_demo = [30, 45, -30];   % degrees
            arm        = set_joint_angles(arm, theta_demo);

            [T_chain, ee_pos] = fk_solve(arm);

            update_plot(ax3d, h_links, h_joints, h_ee, h_trail, h_base, ...
                        h_jlbl, h_eelbl, arm, T_chain, ee_pos, zeros(3, TRAIL_LEN));

            tele_str = build_telemetry(arm, T_chain, ee_pos, 0, 0.0);
            set(h_tele, 'String', tele_str);
            print_console_dashboard(arm, T_chain, ee_pos, 0, 0.0);

            drawnow;

        % ── Manual step-through ────────────────────────────────────────────
        case 'step'
            fprintf('\n  3-DOF RRR Kinematics Simulator — Step Mode\n');
            fprintf('  Enter 3 joint angles [deg], or ''q'' to quit.\n\n');
            frame = 0;

            while ishandle(fig)
                raw = input('  theta [t1 t2 t3] > ', 's');
                if isempty(raw) || strcmpi(strtrim(raw), 'q'), break; end

                vals = str2num(raw); %#ok<ST2NM>
                if numel(vals) ~= 3
                    fprintf('  Please enter exactly 3 angles.\n');
                    continue;
                end

                arm = set_joint_angles(arm, vals);
                [T_chain, ee_pos] = fk_solve(arm);

                trail_buf(:, trail_idx) = ee_pos;
                trail_idx = mod(trail_idx, TRAIL_LEN) + 1;

                update_plot(ax3d, h_links, h_joints, h_ee, h_trail, h_base, ...
                            h_jlbl, h_eelbl, arm, T_chain, ee_pos, trail_buf);

                tele_str = build_telemetry(arm, T_chain, ee_pos, frame, frame*0.1);
                set(h_tele, 'String', tele_str);
                print_console_dashboard(arm, T_chain, ee_pos, frame, frame*0.1);

                drawnow;
                frame = frame + 1;
            end

        otherwise
            error('Unknown mode: %s. Use ''stream'', ''demo'', or ''step''.', mode);
    end

    fprintf('\n  Simulation complete.\n');
end


% =============================================================================
%  build_arm()  —  Construct default 3-DOF RRR DH struct array
% =============================================================================
function arm = build_arm()
    % DHLink fields: name, a[m], alpha[rad], d[m], theta[rad], th_min, th_max

    arm(1).name   = 'Base-Shoulder';
    arm(1).a      = 0.30;
    arm(1).alpha  = 0.0;
    arm(1).d      = 0.15;
    arm(1).theta  = deg2rad(30);
    arm(1).th_min = deg2rad(-180);
    arm(1).th_max = deg2rad( 180);

    arm(2).name   = 'Shoulder-Elbow';
    arm(2).a      = 0.25;
    arm(2).alpha  = 0.0;
    arm(2).d      = 0.0;
    arm(2).theta  = deg2rad(45);
    arm(2).th_min = deg2rad(-135);
    arm(2).th_max = deg2rad( 135);

    arm(3).name   = 'Elbow-Wrist';
    arm(3).a      = 0.20;
    arm(3).alpha  = 0.0;
    arm(3).d      = 0.0;
    arm(3).theta  = deg2rad(-30);
    arm(3).th_min = deg2rad(-135);
    arm(3).th_max = deg2rad( 135);
end


% =============================================================================
%  set_joint_angles()  —  Apply clamped joint angle vector [deg → rad]
% =============================================================================
function arm = set_joint_angles(arm, theta_deg)
    for j = 1:numel(arm)
        rad = deg2rad(theta_deg(j));
        arm(j).theta = max(arm(j).th_min, min(arm(j).th_max, rad));
    end
end


% =============================================================================
%  dh_matrix()  —  Standard DH homogeneous transformation matrix
%
%  T = Rz(theta) · Tz(d) · Tx(a) · Rx(alpha)
%
%  Fully vectorised: no conditional branches inside.
% =============================================================================
function T = dh_matrix(theta, d, a, alpha)
    cT = cos(theta);  sT = sin(theta);
    cA = cos(alpha);  sA = sin(alpha);

    T = [ cT,  -sT*cA,   sT*sA,  a*cT ;
          sT,   cT*cA,  -cT*sA,  a*sT ;
           0,      sA,      cA,     d  ;
           0,       0,       0,     1  ];
end


% =============================================================================
%  fk_solve()  —  Forward Kinematics via sequential matrix product
%
%  Returns:
%    T_chain  — (4×4×n) array of base-frame transforms for each joint
%    ee_pos   — (3×1) end-effector position [x; y; z]
% =============================================================================
function [T_chain, ee_pos] = fk_solve(arm)
    n       = numel(arm);
    T_chain = zeros(4, 4, n);
    T_accum = eye(4);

    for j = 1:n
        T_j = dh_matrix(arm(j).theta, arm(j).d, arm(j).a, arm(j).alpha);
        T_accum = T_accum * T_j;           % Accumulate base-frame transform
        T_chain(:,:,j) = T_accum;
    end

    ee_pos = T_accum(1:3, 4);             % Extract translation column
end


% =============================================================================
%  update_plot()  —  Refresh 3D stick-model handles (no replot overhead)
% =============================================================================
function update_plot(ax3d, h_links, h_joints, h_ee, h_trail, h_base, ...
                     h_jlbl, h_eelbl, arm, T_chain, ee_pos, trail_buf)

    n = numel(arm);

    % Collect joint positions in base frame: origin + each joint
    pts = zeros(3, n+1);           % cols: [origin | j1 | j2 | ... | jn]
    for j = 1:n
        pts(:,j+1) = T_chain(1:3, 4, j);
    end

    % Update link lines
    set(h_links,  'XData', pts(1,:), 'YData', pts(2,:), 'ZData', pts(3,:));

    % Update joint markers (skip origin = base)
    set(h_joints, 'XData', pts(1,2:end), ...
                  'YData', pts(2,2:end), ...
                  'ZData', pts(3,2:end));

    % Update end-effector marker
    set(h_ee,    'XData', ee_pos(1), 'YData', ee_pos(2), 'ZData', ee_pos(3));

    % Update base marker
    set(h_base,  'XData', 0, 'YData', 0, 'ZData', 0);

    % Update EE trail (ring buffer — ignore zeros before wrap)
    valid = any(trail_buf ~= 0, 1);
    if any(valid)
        set(h_trail, 'XData', trail_buf(1, valid), ...
                     'YData', trail_buf(2, valid), ...
                     'ZData', trail_buf(3, valid));
    end

    % Update joint labels
    LABEL_OFFSET = 0.015;
    for j = 1:numel(h_jlbl)
        pos_j = T_chain(1:3, 4, j);
        set(h_jlbl(j), 'Position', pos_j' + LABEL_OFFSET);
    end
    set(h_eelbl, 'Position', ee_pos' + LABEL_OFFSET);

    % Auto-update title with EE coords
    title(ax3d, sprintf('End-Effector:  x=%.3f  y=%.3f  z=%.3f  m', ...
                        ee_pos(1), ee_pos(2), ee_pos(3)), ...
          'Color', [0.5 1 0.6], 'FontSize', 10);
end


% =============================================================================
%  build_telemetry()  —  Compose text-panel dashboard string
% =============================================================================
function str = build_telemetry(arm, T_chain, ee_pos, frame, t)
    n   = numel(arm);
    NL  = sprintf('\n');
    SEP = repmat('─', 1, 48);

    lines = {};
    lines{end+1} = '  ┌─ KINEMATICS TELEMETRY DASHBOARD';
    lines{end+1} = ['  ' SEP];
    lines{end+1} = sprintf('  Frame: %-6d   t = %7.3f s', frame, t);
    lines{end+1} = ['  ' SEP];

    % Joint angles
    lines{end+1} = '  JOINT-SPACE VECTOR';
    for j = 1:n
        lines{end+1} = sprintf('    J%d  %-16s  theta = %+8.3f deg', ...
            j, arm(j).name, rad2deg(arm(j).theta)); %#ok<AGROW>
    end
    lines{end+1} = ['  ' SEP];

    % T matrices (abbreviated: show translation + diagonal of rotation)
    lines{end+1} = '  TRANSFORMATION MATRICES  T_0_i';
    for j = 1:n
        T = T_chain(:,:,j);
        p = T(1:3,4);
        lines{end+1} = sprintf('  T_0_%d [%s]', j, arm(j).name);
        for r = 1:4
            row_str = sprintf(' %8.4f', T(r,:));
            lines{end+1} = ['   |' row_str ' |']; %#ok<AGROW>
        end
        lines{end+1} = sprintf('    pos = [%7.4f  %7.4f  %7.4f] m', p(1), p(2), p(3));
        if j < n, lines{end+1} = ''; end
    end
    lines{end+1} = ['  ' SEP];

    % End-effector
    lines{end+1} = '  END-EFFECTOR';
    lines{end+1} = sprintf('    x = %+9.5f  m', ee_pos(1));
    lines{end+1} = sprintf('    y = %+9.5f  m', ee_pos(2));
    lines{end+1} = sprintf('    z = %+9.5f  m', ee_pos(3));
    lines{end+1} = sprintf('   ||p|| = %9.5f  m', norm(ee_pos));
    lines{end+1} = ['  ' SEP];

    str = strjoin(lines, NL);
end


% =============================================================================
%  print_console_dashboard()  —  Human-readable MATLAB command-window output
% =============================================================================
function print_console_dashboard(arm, T_chain, ee_pos, frame, t)
    SEP = repmat('=', 1, 70);
    fprintf('\n%s\n', SEP);
    fprintf('  AUTONOMOUS SYSTEMS & KINEMATICS SIMULATOR   Frame:%4d   t=%.2fs\n', frame, t);
    fprintf('%s\n', SEP);

    fprintf('  JOINT ANGLES\n');
    fprintf('  %-20s  theta_deg\n', 'Joint');
    fprintf('  %s\n', repmat('-',1,35));
    for j = 1:numel(arm)
        fprintf('  %-20s  %+8.3f deg\n', arm(j).name, rad2deg(arm(j).theta));
    end

    fprintf('\n  TRANSFORMATION MATRICES (Base Frame)\n');
    for j = 1:numel(arm)
        T = T_chain(:,:,j);
        fprintf('\n  T_0_%d  [%s]\n', j, arm(j).name);
        fprintf('  +------------------------------------------------+\n');
        for r = 1:4
            fprintf('  |%s  |\n', sprintf(' %10.4f', T(r,:)));
        end
        fprintf('  +------------------------------------------------+\n');
        fprintf('  Position: x=%8.4f  y=%8.4f  z=%8.4f  [m]\n', ...
                T(1,4), T(2,4), T(3,4));
    end

    fprintf('\n  END-EFFECTOR\n');
    fprintf('  Position = [%8.5f,  %8.5f,  %8.5f] m\n', ee_pos(1), ee_pos(2), ee_pos(3));
    fprintf('  ||p||    = %8.5f m\n', norm(ee_pos));
    fprintf('%s\n\n', SEP);
end


% =============================================================================
%  configure_3d_axes()  —  Style the main 3D plot axes
% =============================================================================
function configure_3d_axes(ax, arm)
    n = numel(arm);
    max_reach = sum([arm.a]) + max([arm.d]);

    axis(ax, 'equal');
    xlim(ax, [-max_reach, max_reach] * 1.2);
    ylim(ax, [-max_reach, max_reach] * 1.2);
    zlim(ax, [-0.05, max_reach * 1.4]);
    grid(ax, 'on');
    xlabel(ax, 'X [m]', 'Color', [0.7 0.9 1]);
    ylabel(ax, 'Y [m]', 'Color', [0.7 0.9 1]);
    zlabel(ax, 'Z [m]', 'Color', [0.7 0.9 1]);
    title(ax, '3-DOF RRR Manipulator — Live Forward Kinematics', ...
          'Color', [0.6 1 0.7], 'FontSize', 11, 'FontWeight', 'bold');
    ax.Color           = [0.07 0.07 0.11];
    ax.XColor          = [0.5  0.6  0.7];
    ax.YColor          = [0.5  0.6  0.7];
    ax.ZColor          = [0.5  0.6  0.7];
    ax.GridColor       = [0.3  0.3  0.35];
    ax.GridAlpha       = 0.4;
    ax.MinorGridAlpha  = 0.15;
    view(ax, 35, 22);
    hold(ax, 'on');

    % Draw world-frame axes (RGB = XYZ)
    ALEN = max_reach * 0.25;
    quiver3(ax, 0,0,0, ALEN,0,0, 0, 'r', 'LineWidth', 1.5, 'MaxHeadSize', 0.5);
    quiver3(ax, 0,0,0, 0,ALEN,0, 0, 'g', 'LineWidth', 1.5, 'MaxHeadSize', 0.5);
    quiver3(ax, 0,0,0, 0,0,ALEN, 0, 'b', 'LineWidth', 1.5, 'MaxHeadSize', 0.5);
    text(ax, ALEN*1.1, 0, 0, 'X', 'Color', 'r', 'FontWeight', 'bold');
    text(ax, 0, ALEN*1.1, 0, 'Y', 'Color', 'g', 'FontWeight', 'bold');
    text(ax, 0, 0, ALEN*1.1, 'Z', 'Color', 'b', 'FontWeight', 'bold');
end
