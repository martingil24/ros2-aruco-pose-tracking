% analyze_variance.m
% Precision of the pose estimate with a static marker: standard deviation of
% x, y and heading, raw vs filtered, for several values of alpha.
% Data recorded with tools/record_poses.py into docs/data/static_alpha<a>.csv

here = fileparts(mfilename('fullpath'));
dataDir = fullfile(here, '..', 'docs', 'data');
alphas = [0.0 0.5 0.9];

results = table();
figure('Name', 'Static marker: raw vs filtered x');
for k = 1:numel(alphas)
    a = alphas(k);
    T = readtable(fullfile(dataDir, sprintf('static_alpha%.1f.csv', a)), 'TextType', 'string');

    for src = ["raw", "filtered"]
        S = T(T.source == src, :);
        h = unwrap(S.heading);  % avoid jumps at +-pi
        row = table(a, src, height(S), 1000 * std(S.x), 1000 * std(S.y), rad2deg(std(h)), ...
            'VariableNames', {'alpha', 'source', 'samples', 'std_x_mm', 'std_y_mm', 'std_heading_deg'});
        results = [results; row]; %#ok<AGROW>
    end

    raw = T(T.source == "raw", :);
    filtered = T(T.source == "filtered", :);
    subplot(numel(alphas), 1, k);
    plot(raw.t, 1000 * (raw.x - mean(raw.x)), 'b');
    hold on;
    plot(filtered.t, 1000 * (filtered.x - mean(raw.x)), 'r', 'LineWidth', 1.5);
    hold off;
    grid on;
    title(sprintf('\\alpha = %.1f', a));
    ylabel('x - mean [mm]');
    legend('raw', 'filtered');
end
xlabel('time [s]');

% Theoretical reduction of the standard deviation for white noise
results.theory_ratio = sqrt((1 - results.alpha) ./ (1 + results.alpha));
results.theory_ratio(results.source == "raw") = 1;

disp(results);
writetable(results, fullfile(dataDir, 'variance_results.csv'));
