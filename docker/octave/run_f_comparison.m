% Headless Octave driver for MATLAB_code/f_comparison_to_a_star.m (paper's visibility-planner
% vs. A* comparison on 10 random 100x100 maps with 25 rectangular obstacles).
% Graphics calls are shadowed by no-op stubs; the algorithm code is run unmodified.
warning('off', 'Octave:shadowed-function');
addpath(fullfile(fileparts(mfilename('fullpath')), 'stubs'));
cd(fullfile(getenv('VHPP_REPO'), 'MATLAB_code'));
f_comparison_to_a_star
printf('[octave] path length visibility mean/min/max: %.2f %.2f %.2f\n', mean(distances_visibility), min(distances_visibility), max(distances_visibility));
printf('[octave] path length A* (CD=4) mean/min/max:  %.2f %.2f %.2f\n', mean(distances_a_star), min(distances_a_star), max(distances_a_star));
printf('[octave] time visibility [s] mean/min/max:     %.4f %.4f %.4f\n', mean(times_visibility), min(times_visibility), max(times_visibility));
printf('[octave] time A* [s] mean/min/max:             %.4f %.4f %.4f\n', mean(times_a_star), min(times_a_star), max(times_a_star));
printf('[octave] per-map length ratio visibility/A*: %s\n', mat2str((distances_visibility ./ distances_a_star)', 3));
printf('[octave] maps: %d, A* failures (nan): %d\n', numel(distances_a_star), sum(isnan(distances_a_star)));
