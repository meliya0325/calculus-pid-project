clc; clear; close all;

m  = 1.0;       
dt = 0.005;     
T  = 15.0;      
t  = 0:dt:T;
N  = length(t);

x_ref = zeros(1, N);
x_ref(t >= 2.0) = 10.0;        
disturbance = zeros(1, N);
disturbance(t >= 6.0) = 5.0;   

ctrl(1).name  = 'P Control';
ctrl(1).Kp    = 4.0;
ctrl(1).Ki    = 0.0;
ctrl(1).Kd    = 0.0;
ctrl(1).color = [0.20 0.40 0.80];
ctrl(2).name  = 'PD Control';
ctrl(2).Kp    = 4.0;
ctrl(2).Ki    = 0.0;
ctrl(2).Kd    = 2.5;
ctrl(2).color = [0.85 0.45 0.10];
ctrl(3).name  = 'PID Control';
ctrl(3).Kp    = 6.0;
ctrl(3).Ki    = 2.0;
ctrl(3).Kd    = 3.5;
ctrl(3).color = [0.10 0.60 0.30];

res = struct();
fprintf('\n======== CUBESAT PID TESTBENCH PERFORMANCE METRICS ========\n');
for c = 1:3
    [x, v, e, u] = simulate_cubesat(t, x_ref, disturbance, ...
                       ctrl(c).Kp, ctrl(c).Ki, ctrl(c).Kd, m, dt);
    res(c).x = x;
    res(c).v = v;
    res(c).e = e;
    res(c).u = u;
    res(c).metrics = compute_metrics(t, x, x_ref, e, 2.0);
    mout = res(c).metrics;
    fprintf('%-12s | OS: %6.2f%%  Ts: %6.3fs  ess: %7.4f  IAE: %7.3f\n', ...
        ctrl(c).name, mout.OS, mout.Ts, mout.ess, mout.IAE);
end

fig = figure('Name', 'CubeSat PID Visual Simulation', ...
             'Position', [80 60 1200 750], ...
             'Color', [0.08 0.10 0.14]);
sgtitle('MATH1002 — CubeSat Docking PID Control Visual Simulation', ...
        'FontSize', 14, 'FontWeight', 'bold', 'Color', 'w');

ax_space = subplot(3, 4, [1 2 3 4]);
setup_space_axes(ax_space);

ax_pos = subplot(3,4,5);  setup_plot_axes(ax_pos, 'Position x(t) [m]');
ax_err = subplot(3,4,6);  setup_plot_axes(ax_err, 'Error e(t) [m]');
ax_u   = subplot(3,4,7);  setup_plot_axes(ax_u,   'Thrust Force u(t) [N]');
ax_v   = subplot(3,4,8);  setup_plot_axes(ax_v,   'Velocity v(t) [m/s]');

ax_m1 = subplot(3,4,9);   setup_metric_axes(ax_m1);
ax_m2 = subplot(3,4,10);  setup_metric_axes(ax_m2);
ax_m3 = subplot(3,4,11);  setup_metric_axes(ax_m3);
ax_m4 = subplot(3,4,12);  setup_metric_axes(ax_m4);

show_metrics(ax_m1, ax_m2, ax_m3, ax_m4, res, ctrl);

anim_ctrl = 3;   
xd  = res(anim_ctrl).x;
ed  = res(anim_ctrl).e;
ud  = res(anim_ctrl).u;
vd  = res(anim_ctrl).v;
col = ctrl(anim_ctrl).color;

axes(ax_pos);
hl_ref = plot(ax_pos, t, x_ref, 'w--', 'LineWidth', 1.2); hold(ax_pos,'on');
hl_pos = plot(ax_pos, t(1), xd(1), '-', 'Color', col, 'LineWidth', 2);
legend(ax_pos, {'x_{ref}', ctrl(anim_ctrl).name}, ...
       'TextColor','w','Color',[0.15 0.18 0.22],'EdgeColor','none','FontSize',8);
hl_err = plot(ax_err, t(1), ed(1), '-', 'Color', [0.85 0.45 0.10], 'LineWidth', 2);
yline(ax_err, 0, 'w--', 'LineWidth', 0.8);
hl_u   = plot(ax_u,   t(1), ud(1), '-', 'Color', [0.10 0.60 0.30], 'LineWidth', 2);
hl_v   = plot(ax_v,   t(1), vd(1), '-', 'Color', [0.55 0.30 0.80], 'LineWidth', 2);

axes(ax_space); hold(ax_space, 'on');
iss_x = 10.0;
fill(ax_space, iss_x + [-0.3 0.3 0.3 -0.3], ...
               [-0.4  -0.4  0.4  0.4], ...
               [0.20 0.45 0.80], 'EdgeColor', 'c', 'LineWidth', 1.5);
fill(ax_space, iss_x + [-0.7 -0.31 -0.31 -0.7], [-0.12 -0.12 0.12 0.12], ...
     [0.30 0.60 0.90], 'EdgeColor', 'none');  
fill(ax_space, iss_x + [0.31 0.7 0.7 0.31],  [-0.12 -0.12 0.12 0.12], ...
     [0.30 0.60 0.90], 'EdgeColor', 'none');  
text(ax_space, iss_x, -0.65, 'ISS', 'Color', 'c', 'FontSize', 9, ...
     'HorizontalAlignment', 'center', 'FontWeight', 'bold');

plot(ax_space, [0 10], [0 0], '--', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.8);

cubesat = fill(ax_space, ...
    xd(1) + [-0.18 0.18 0.18 -0.18], ...
    [-0.18 -0.18 0.18 0.18], ...
    [0.90 0.92 0.95], 'EdgeColor', col, 'LineWidth', 2);
solar_L = fill(ax_space, xd(1) + [-0.45 -0.19 -0.19 -0.45], [-0.06 -0.06 0.06 0.06], ...
               [0.20 0.55 0.90], 'EdgeColor','none');
solar_R = fill(ax_space, xd(1) + [0.19 0.45 0.45 0.19], [-0.06 -0.06 0.06 0.06], ...
               [0.20 0.55 0.90], 'EdgeColor','none');
cubesat_label = text(ax_space, xd(1), -0.65, 'CubeSat', 'Color', 'w', ...
    'FontSize', 8, 'HorizontalAlignment', 'center');

quiv_h = quiver(ax_space, xd(1), 0, 0.01, 0, 0, 'Color', [1 0.7 0.1], 'LineWidth', 2, ...
                'MaxHeadSize', 1.5);

time_txt = text(ax_space, 0.2, 0.75, 't = 0.00 s', ...
    'Color', 'w', 'FontSize', 10, 'FontWeight', 'bold');
stat_txt = text(ax_space, 0.2, -0.80, '', ...
    'Color', [1 0.85 0.3], 'FontSize', 9);
dist_txt = text(ax_space, 5.0, 0.80, '', ...
    'Color', [1 0.6 0.1], 'FontSize', 9, ...
    'HorizontalAlignment','center','FontWeight','bold');

stride = max(1, round(N / 400));
fprintf('\nAnimation starting... Close the window to stop.\n');
for k = 1:stride:N
    if ~ishandle(fig), break; end  
    cx = xd(k);
    set(cubesat,      'XData', cx + [-0.18 0.18 0.18 -0.18]);
    set(solar_L,      'XData', cx + [-0.45 -0.19 -0.19 -0.45]);
    set(solar_R,      'XData', cx + [0.19 0.45 0.45 0.19]);
    set(cubesat_label,'Position', [cx, -0.65, 0]);
    
    accel     = ud(k) / m;
    arrow_len = sign(accel) * min(abs(accel)*0.05, 1.5);
    set(quiv_h, 'XData', cx, 'UData', arrow_len);
    
    set(time_txt, 'String', sprintf('t = %.2f s   |   x = %.3f m', t(k), cx));
    if t(k) >= 6.0
        set(dist_txt, 'String', sprintf('Solar disturbance active: %.1f N', disturbance(k)));
    else
        set(dist_txt, 'String', '');
    end
    if t(k) < 2.0
        set(stat_txt, 'String', 'Holding initial position — awaiting step command');
    elseif t(k) < 6.0
        set(stat_txt, 'String', sprintf('Docking maneuver in progress  |  Error: %.4f m', ed(k)));
    else
        set(stat_txt, 'String', sprintf('Disturbance + Maneuver active  |  Error: %.4f m', ed(k)));
    end
    
    set(hl_pos, 'XData', t(1:k), 'YData', xd(1:k));
    set(hl_err, 'XData', t(1:k), 'YData', ed(1:k));
    set(hl_u,   'XData', t(1:k), 'YData', ud(1:k));
    set(hl_v,   'XData', t(1:k), 'YData', vd(1:k));
    drawnow limitrate;
    pause(0.001);
end

if ishandle(fig)
    for c = 1:3
        plot(ax_pos, t, res(c).x, '-', 'Color', ctrl(c).color, 'LineWidth', 1.2, ...
             'DisplayName', ctrl(c).name);
        plot(ax_err, t, res(c).e, '-', 'Color', ctrl(c).color, 'LineWidth', 1.0);
        plot(ax_u,   t, res(c).u, '-', 'Color', ctrl(c).color, 'LineWidth', 1.0);
        plot(ax_v,   t, res(c).v, '-', 'Color', ctrl(c).color, 'LineWidth', 1.0);
    end
    all_lines = findobj(ax_pos, 'Type', 'line');
    legend(ax_pos, [hl_ref, all_lines(3), all_lines(2), all_lines(1)], ...
        {'xref', 'P Control', 'PD Control', 'PID Control'}, ...
        'TextColor','w','Color',[0.15 0.18 0.22],'EdgeColor','none','FontSize',8);
    set(time_txt, 'String', 'Simulation complete');
    set(stat_txt, 'String', 'All three controllers overlaid on plots');
    fprintf('Simulation complete.\n');
end

function setup_space_axes(ax)
    set(ax, 'Color', [0.05 0.07 0.12], 'XColor', 'none', 'YColor', 'none', ...
        'XLim', [-0.5 11], 'YLim', [-1 1]);
    hold(ax, 'on');
    rng(42);
    scatter(ax, rand(1,120)*11 - 0.5, rand(1,120)*2 - 1, ...
            rand(1,120)*8 + 1, 'w', 'filled', 'MarkerFaceAlpha', 0.5);
    title(ax, 'Space Animation — CubeSat ISS Docking Maneuver', ...
          'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold');
end

function setup_plot_axes(ax, ylab)
    set(ax, 'Color', [0.10 0.12 0.16], ...
            'XColor', [0.70 0.72 0.75], 'YColor', [0.70 0.72 0.75], ...
            'GridColor', [0.30 0.32 0.35], 'GridAlpha', 0.5, ...
            'FontSize', 8, 'XLim', [0 15]);
    grid(ax, 'on'); hold(ax, 'on');
    xlabel(ax, 'Time (s)', 'Color', [0.65 0.68 0.72], 'FontSize', 8);
    ylabel(ax, ylab,       'Color', [0.65 0.68 0.72], 'FontSize', 8);
    xline(ax, 2.0, ':', 'Color', [0.6 0.8 0.6], 'LineWidth', 0.8);   
    xline(ax, 6.0, ':', 'Color', [1.0 0.5 0.1], 'LineWidth', 1.0);   
end

function setup_metric_axes(ax)
    set(ax, 'Color', [0.10 0.12 0.16], 'XColor', 'none', 'YColor', 'none');
    hold(ax, 'on');
end

function show_metrics(ax1, ax2, ax3, ax4, res, ctrl)
    labels = {'Overshoot OS (%)', 'Settling Time Ts (s)', 'Steady-State Error ess', 'IAE'};
    axs    = {ax1, ax2, ax3, ax4};
    fields = {'OS', 'Ts', 'ess', 'IAE'};
    for i = 1:4
        ax = axs{i};
        cla(ax);
        text(ax, 0.5, 0.90, labels{i}, 'Units','normalized', ...
             'HorizontalAlignment','center','Color',[0.65 0.68 0.72], ...
             'FontSize', 8, 'FontWeight','bold');
        for c = 1:3
            val = res(c).metrics.(fields{i});
            if isnan(val)
                valstr = 'NaN';
            elseif strcmp(fields{i},'OS')
                valstr = sprintf('%.2f%%', val);
            elseif strcmp(fields{i},'Ts')
                valstr = sprintf('%.3f s', val);
            elseif strcmp(fields{i},'ess')
                valstr = sprintf('%.4f m', val);
            else
                valstr = sprintf('%.3f', val);
            end
            text(ax, 0.5, 0.65 - (c-1)*0.23, ...
                 sprintf('%s:  %s', ctrl(c).name, valstr), ...
                 'Units','normalized','HorizontalAlignment','center', ...
                 'Color', ctrl(c).color, 'FontSize', 8);
        end
        set(ax, 'XLim',[0 1],'YLim',[0 1]);
    end
end

function [x, v, e_out, u_out] = simulate_cubesat(t, x_ref, disturbance, Kp, Ki, Kd, m, dt)
    N      = length(t);
    x      = zeros(1, N);
    v      = zeros(1, N);
    e_out  = zeros(1, N);
    u_out  = zeros(1, N);
    int_e  = 0;
    prev_e = 0;
    WLIM   = 50;   
    for k = 2:N
        e     = x_ref(k-1) - x(k-1);
        int_e = max(-WLIM, min(WLIM, int_e + e * dt));
        de    = (e - prev_e) / dt;
        u     = Kp*e + Ki*int_e + Kd*de;
        prev_e     = e;
        e_out(k-1) = e;
        u_out(k-1) = u;
        a    = (u + disturbance(k-1)) / m;   
        v(k) = v(k-1) + a * dt;              
        x(k) = x(k-1) + v(k) * dt;           
    end
    e_out(N) = x_ref(N) - x(N);
    u_out(N) = u_out(N-1);
end

function metrics = compute_metrics(t, x, x_ref, e, step_time)
    ref_val  = max(x_ref);
    step_idx = find(t >= step_time, 1);
    x_post     = x(step_idx:end);
    x_max      = max(x_post);
    metrics.OS = max(0, ((x_max - ref_val) / ref_val) * 100);
    band       = 0.02 * ref_val;
    metrics.Ts = NaN;
    for k = step_idx:length(t)
        if all(abs(x(k:end) - ref_val) <= band)
            metrics.Ts = t(k) - step_time;
            break;
        end
    end
    final_idx   = t >= (max(t) - 1.0);
    metrics.ess = mean(abs(e(final_idx)));
    metrics.IAE = trapz(t, abs(e));
end