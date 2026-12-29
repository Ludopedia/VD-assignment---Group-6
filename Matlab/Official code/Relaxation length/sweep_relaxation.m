function sweep_relaxation(sigma_values, vehicle_param, inputs, base_dir)
% Runs the full simulation for several relaxation lengths (same TV gain,
% same inputs) and plots performance metrics versus sigma.

    n   = numel(sigma_values);
    met = zeros(n, 4);   % [max|v|, RMS(r_ref - r), max|beta_rear|, saturation %]

    for i = 1:n
        vp = vehicle_param;
        vp.relax   = sigma_values(i) > 0;          % sigma = 0 -> model without relaxation
        vp.sigma_x = max(sigma_values(i), 1e-3);   % avoid division by zero (unused if relax = false)
        vp.sigma_y = vp.sigma_x;

        [~, d] = time_integration(vp, inputs);

        dT = 0.5*(d(:,35) - d(:,36));              % torque-vectoring torque per wheel [Nm]
        met(i,:) = [max(abs(d(:,22))), ...                         % peak lateral velocity [m/s]
                    rms(d(:,34) - d(:,25)), ...                    % yaw-rate tracking error [rad/s]
                    rad2deg(max(abs(d(:,19:20)), [], 'all')), ...  % peak rear slip angle [deg]
                    100*mean(abs(dT) >= 0.99*vp.dT_max)];          % time TV torque is saturated [%]
    end

    % ---- Print table
    fprintf('\n%-8s | %-10s | %-14s | %-14s | %-8s\n', ...
            'sigma[m]', 'max|v|', 'RMS r_err', 'max beta_r', 'Sat[%]');
    fprintf('%s\n', repmat('-', 1, 64));
    for i = 1:n
        fprintf('%-8.2f | %-10.3f | %-14.4f | %-14.2f | %-8.1f\n', sigma_values(i), met(i,:));
    end

    % ---- Plot
    labels = {'max |v| [m/s]', 'RMS(r_{ref} - r) [rad/s]', ...
              'max |\beta_{rear}| [deg]', 'TV saturation [%]'};
    fig = figure('Name', 'Sensitivity to relaxation length', 'Color', 'w', ...
                 'Position', [100 100 1000 600]);
    tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    for j = 1:4
        ax = nexttile(tl);
        plot(ax, sigma_values, met(:,j), 'o-', 'LineWidth', 1.6, 'MarkerFaceColor', 'auto');
        hold(ax, 'on');
        xline(ax, 0.5, 'k:', '\sigma = 0.5 m', 'LabelVerticalAlignment', 'bottom');
        grid(ax, 'on'); xlabel(ax, '\sigma [m]'); ylabel(ax, labels{j});
    end
    title(tl, sprintf('Torque vectoring performance vs. relaxation length (K_{tv} = %g)', ...
                      vehicle_param.K_tv));

    % ---- Export
    %% Output folder

func_dir = fileparts(mfilename('fullpath'));
img_dir  = fullfile(func_dir, 'figures');
if ~isfolder(img_dir), mkdir(img_dir); end

fig = figure('Name', 'Section 1: MATLAB vs. Simcenter 3D Motion', ...
             'Color', 'w', 'Position', [100, 80, 1050, 700]);
tg  = uitabgroup(fig);

    exportgraphics(fig, fullfile(img_dir, sprintf('10_relaxation_sweep_K%g.png', vehicle_param.K_tv)), ...
                   'Resolution', 300, 'BackgroundColor', 'white');
end