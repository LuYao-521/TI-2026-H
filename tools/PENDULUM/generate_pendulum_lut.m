%% Generate the pipe-angle to X42S-pulse lookup table.
% The geometry and assembly branch below must stay consistent with
% bsp/board_config.h and middleware/pendulum_kinematics.c.

clear;
clc;

pipe_length_mm = 286.0;
pipe_offset_mm = 21.0;
link_length_mm = 36.0;
crank_length_mm = 39.0;
hinge_x_mm = 247.0;
hinge_y_mm = 58.0;
mechanical_start_deg = -7.91;

pipe_min_deg = -5.0;
pipe_max_deg = 5.0;
pipe_step_deg = 0.1;
x42_pulses_per_rev = 51200;

script_path = mfilename('fullpath');
script_dir = fileparts(script_path);
project_dir = fullfile(fileparts(fileparts(script_dir)), 'firmware');
middleware_dir = fullfile(project_dir, 'middleware');
header_path = fullfile(middleware_dir, 'pendulum_lut.h');
source_path = fullfile(middleware_dir, 'pendulum_lut.c');

geometry = struct( ...
    'pipe_mm', pipe_length_mm, ...
    'offset_mm', pipe_offset_mm, ...
    'link_mm', link_length_mm, ...
    'crank_mm', crank_length_mm, ...
    'hinge_x_mm', hinge_x_mm, ...
    'hinge_y_mm', hinge_y_mm);

pipe_angle_deg = pipe_min_deg:pipe_step_deg:pipe_max_deg;
entry_count = numel(pipe_angle_deg);
motor_offset_deg = zeros(size(pipe_angle_deg));

[start_crank_deg, reachable] = crank_angle_for_pipe( ...
    mechanical_start_deg, geometry);
if ~reachable
    error('Mechanical start angle %.3f deg is unreachable.', ...
        mechanical_start_deg);
end

for index = 1:entry_count
    [target_crank_deg, reachable] = crank_angle_for_pipe( ...
        pipe_angle_deg(index), geometry);
    if ~reachable
        error('Pipe angle %.3f deg is unreachable.', ...
            pipe_angle_deg(index));
    end
    motor_offset_deg(index) = wrap_degrees( ...
        target_crank_deg - start_crank_deg);
end

motor_pulses = round_away_from_zero( ...
    motor_offset_deg * x42_pulses_per_rev / 360.0);

pulse_delta = diff(motor_pulses);
pulses_increasing = all(pulse_delta > 0);
pulses_decreasing = all(pulse_delta < 0);
if ~(pulses_increasing || pulses_decreasing)
    error(['Generated pulse table is not strictly monotonic. ' ...
           'Check geometry, assembly branch, and angle range.']);
end

fprintf('Generating %d lookup entries...\n', entry_count);
fprintf('Pipe range: %.1f to %.1f deg, step %.1f deg\n', ...
    pipe_min_deg, pipe_max_deg, pipe_step_deg);
fprintf('Motor range: %.6f to %.6f deg\n', ...
    motor_offset_deg(1), motor_offset_deg(end));
fprintf('Pulse range: %d to %d pulses\n', ...
    motor_pulses(1), motor_pulses(end));
fprintf('Pulse direction: %s\n', ...
    select_text(pulses_increasing, 'increasing', 'decreasing'));

write_header(header_path, pipe_min_deg, pipe_max_deg, pipe_step_deg, ...
    entry_count);
write_source(source_path, motor_pulses, pulses_increasing);

figure('Name', 'Pendulum lookup table verification', 'Color', 'w');
subplot(2, 1, 1);
plot(pipe_angle_deg, motor_offset_deg, 'o-', 'LineWidth', 1.2);
grid on;
xlabel('Pipe angle (deg)');
ylabel('Motor offset (deg)');
title('Four-bar kinematics');

subplot(2, 1, 2);
stairs(pipe_angle_deg, motor_pulses, 'LineWidth', 1.2);
grid on;
xlabel('Pipe angle (deg)');
ylabel('X42S pulse position');
title('Generated integer lookup table');

fprintf('Generated:\n  %s\n  %s\n', header_path, source_path);

%% Calculate the crank angle for the selected physical assembly branch.
function [crank_angle_deg, reachable] = crank_angle_for_pipe( ...
    pipe_angle_deg, geometry)

phi = -deg2rad(pipe_angle_deg);
bx = geometry.hinge_x_mm ...
     - geometry.pipe_mm * cos(phi) ...
     + geometry.offset_mm * sin(phi);
by = geometry.hinge_y_mm ...
     - geometry.pipe_mm * sin(phi) ...
     - geometry.offset_mm * cos(phi);

distance_squared = bx * bx + by * by;
distance = sqrt(distance_squared);
maximum_distance = geometry.crank_mm + geometry.link_mm;
minimum_distance = abs(geometry.crank_mm - geometry.link_mm);

reachable = distance > 0.001 && ...
            distance <= maximum_distance && ...
            distance >= minimum_distance;
if ~reachable
    crank_angle_deg = NaN;
    return;
end

along = (geometry.crank_mm^2 - geometry.link_mm^2 + ...
         distance_squared) / (2.0 * distance);
height_squared = geometry.crank_mm^2 - along^2;
if height_squared < -0.001
    crank_angle_deg = NaN;
    reachable = false;
    return;
end
height = sqrt(max(height_squared, 0.0));

base_x = along * bx / distance;
base_y = along * by / distance;

% Select the same lower-left intersection branch as the firmware.
crank_x = base_x + height * (-by / distance);
crank_y = base_y + height * ( bx / distance);
crank_angle_deg = atan2d(crank_y, crank_x);
end

%% Wrap an angle to the signed shortest-path interval.
function angle_deg = wrap_degrees(angle_deg)
while angle_deg > 180.0
    angle_deg = angle_deg - 360.0;
end
while angle_deg < -180.0
    angle_deg = angle_deg + 360.0;
end
end

%% Match the C firmware's round-to-nearest, ties-away-from-zero behavior.
function rounded = round_away_from_zero(value)
rounded = zeros(size(value), 'int32');
positive = value >= 0.0;
rounded(positive) = int32(floor(value(positive) + 0.5));
rounded(~positive) = int32(ceil(value(~positive) - 0.5));
end

%% Select one of two character vectors without requiring string objects.
function text = select_text(condition, true_text, false_text)
if condition
    text = true_text;
else
    text = false_text;
end
end

%% Write the generated public lookup-table interface.
function write_header(path, minimum_deg, maximum_deg, step_deg, count)
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));

minimum_cdeg = round(minimum_deg * 100.0);
maximum_cdeg = round(maximum_deg * 100.0);
step_cdeg = round(step_deg * 100.0);

fprintf(fid, '#ifndef PENDULUM_LUT_H\n');
fprintf(fid, '#define PENDULUM_LUT_H\n\n');
fprintf(fid, '#include <stdbool.h>\n');
fprintf(fid, '#include <stdint.h>\n\n');
fprintf(fid, '#define PENDULUM_LUT_MIN_CDEG   (%d)\n', minimum_cdeg);
fprintf(fid, '#define PENDULUM_LUT_MAX_CDEG   (%d)\n', maximum_cdeg);
fprintf(fid, '#define PENDULUM_LUT_STEP_CDEG  (%d)\n', step_cdeg);
fprintf(fid, '#define PENDULUM_LUT_COUNT      (%dU)\n\n', count);

write_c_function_comment(fid, ...
    'PendulumLut_PipeCdegToPulses(int16_t pipe_cdeg, int32_t *pulses)', ...
    'pipe_cdeg: requested pipe angle in 0.01 degree; pulses: output X42S pulse position', ...
    'true when the angle is inside the generated table, otherwise false', ...
    'Converts a pipe angle to motor pulses with integer linear interpolation.');
fprintf(fid, ['bool PendulumLut_PipeCdegToPulses(' ...
              'int16_t pipe_cdeg, int32_t *pulses);\n\n']);

write_c_function_comment(fid, ...
    'PendulumLut_PulsesToPipeCdeg(int32_t pulses, int16_t *pipe_cdeg)', ...
    'pulses: software X42S pulse position; pipe_cdeg: output pipe angle in 0.01 degree', ...
    'true when the pulse position is inside the generated table, otherwise false', ...
    'Converts motor pulses to an estimated pipe angle without floating-point math.');
fprintf(fid, ['bool PendulumLut_PulsesToPipeCdeg(' ...
              'int32_t pulses, int16_t *pipe_cdeg);\n\n']);

fprintf(fid, '#endif\n');
clear cleanup;
end

%% Write the generated table and integer interpolation implementation.
function write_source(path, pulse_table, pulses_increasing)
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));

fprintf(fid, '#include "pendulum_lut.h"\n\n');
fprintf(fid, '#include <stddef.h>\n\n');
fprintf(fid, '#define PENDULUM_LUT_PULSES_INCREASING (%dU)\n\n', ...
    pulses_increasing);
fprintf(fid, 'static const int32_t g_pipe_pulses[PENDULUM_LUT_COUNT] = {\n');
for index = 1:numel(pulse_table)
    if mod(index - 1, 8) == 0
        fprintf(fid, '    ');
    end
    fprintf(fid, '%d', pulse_table(index));
    if index < numel(pulse_table)
        fprintf(fid, ',');
        if mod(index, 8) ~= 0
            fprintf(fid, ' ');
        end
    end
    if mod(index, 8) == 0 || index == numel(pulse_table)
        fprintf(fid, '\n');
    end
end
fprintf(fid, '};\n\n');

write_c_function_comment(fid, ...
    'divide_round_nearest(int32_t numerator, int32_t denominator)', ...
    'numerator: signed dividend; denominator: positive divisor', ...
    'signed quotient rounded to the nearest integer', ...
    'Provides deterministic interpolation rounding without floating-point math.');
fprintf(fid, 'static int32_t divide_round_nearest(\n');
fprintf(fid, '    int32_t numerator, int32_t denominator)\n');
fprintf(fid, '{\n');
fprintf(fid, '    if (numerator >= 0) {\n');
fprintf(fid, '        return (numerator + denominator / 2) / denominator;\n');
fprintf(fid, '    }\n');
fprintf(fid, '    return (numerator - denominator / 2) / denominator;\n');
fprintf(fid, '}\n\n');

write_c_function_comment(fid, ...
    'PendulumLut_PipeCdegToPulses(int16_t pipe_cdeg, int32_t *pulses)', ...
    'pipe_cdeg: requested pipe angle in 0.01 degree; pulses: output X42S pulse position', ...
    'true when the angle is inside the generated table, otherwise false', ...
    'Converts a pipe angle to motor pulses with integer linear interpolation.');
fprintf(fid, 'bool PendulumLut_PipeCdegToPulses(\n');
fprintf(fid, '    int16_t pipe_cdeg, int32_t *pulses)\n');
fprintf(fid, '{\n');
fprintf(fid, '    int32_t offset;\n');
fprintf(fid, '    int32_t remainder;\n');
fprintf(fid, '    int32_t delta;\n');
fprintf(fid, '    uint32_t index;\n\n');
fprintf(fid, '    if (pulses == NULL ||\n');
fprintf(fid, '        pipe_cdeg < PENDULUM_LUT_MIN_CDEG ||\n');
fprintf(fid, '        pipe_cdeg > PENDULUM_LUT_MAX_CDEG) {\n');
fprintf(fid, '        return false;\n');
fprintf(fid, '    }\n');
fprintf(fid, '    if (pipe_cdeg == PENDULUM_LUT_MAX_CDEG) {\n');
fprintf(fid, '        *pulses = g_pipe_pulses[PENDULUM_LUT_COUNT - 1U];\n');
fprintf(fid, '        return true;\n');
fprintf(fid, '    }\n\n');
fprintf(fid, '    offset = (int32_t)pipe_cdeg - PENDULUM_LUT_MIN_CDEG;\n');
fprintf(fid, '    index = (uint32_t)(offset / PENDULUM_LUT_STEP_CDEG);\n');
fprintf(fid, '    remainder = offset %% PENDULUM_LUT_STEP_CDEG;\n');
fprintf(fid, '    delta = g_pipe_pulses[index + 1U] - g_pipe_pulses[index];\n');
fprintf(fid, '    *pulses = g_pipe_pulses[index] + divide_round_nearest(\n');
fprintf(fid, '        delta * remainder, PENDULUM_LUT_STEP_CDEG);\n');
fprintf(fid, '    return true;\n');
fprintf(fid, '}\n\n');

write_c_function_comment(fid, ...
    'PendulumLut_PulsesToPipeCdeg(int32_t pulses, int16_t *pipe_cdeg)', ...
    'pulses: software X42S pulse position; pipe_cdeg: output pipe angle in 0.01 degree', ...
    'true when the pulse position is inside the generated table, otherwise false', ...
    'Converts motor pulses to an estimated pipe angle without floating-point math.');
fprintf(fid, 'bool PendulumLut_PulsesToPipeCdeg(\n');
fprintf(fid, '    int32_t pulses, int16_t *pipe_cdeg)\n');
fprintf(fid, '{\n');
fprintf(fid, '    uint32_t index;\n\n');
fprintf(fid, '    if (pipe_cdeg == NULL) {\n');
fprintf(fid, '        return false;\n');
fprintf(fid, '    }\n');
fprintf(fid, '#if PENDULUM_LUT_PULSES_INCREASING\n');
fprintf(fid, '    if (pulses < g_pipe_pulses[0] ||\n');
fprintf(fid, '        pulses > g_pipe_pulses[PENDULUM_LUT_COUNT - 1U]) {\n');
fprintf(fid, '        return false;\n');
fprintf(fid, '    }\n');
fprintf(fid, '#else\n');
fprintf(fid, '    if (pulses > g_pipe_pulses[0] ||\n');
fprintf(fid, '        pulses < g_pipe_pulses[PENDULUM_LUT_COUNT - 1U]) {\n');
fprintf(fid, '        return false;\n');
fprintf(fid, '    }\n');
fprintf(fid, '#endif\n\n');
fprintf(fid, '    for (index = 0U; index + 1U < PENDULUM_LUT_COUNT; index++) {\n');
fprintf(fid, '        int32_t first = g_pipe_pulses[index];\n');
fprintf(fid, '        int32_t second = g_pipe_pulses[index + 1U];\n');
fprintf(fid, '        int32_t pulse_offset;\n');
fprintf(fid, '        int32_t pulse_span;\n');
fprintf(fid, '        int32_t angle_offset;\n');
fprintf(fid, '#if PENDULUM_LUT_PULSES_INCREASING\n');
fprintf(fid, '        if (pulses < first || pulses > second) continue;\n');
fprintf(fid, '        pulse_offset = pulses - first;\n');
fprintf(fid, '        pulse_span = second - first;\n');
fprintf(fid, '#else\n');
fprintf(fid, '        if (pulses > first || pulses < second) continue;\n');
fprintf(fid, '        pulse_offset = first - pulses;\n');
fprintf(fid, '        pulse_span = first - second;\n');
fprintf(fid, '#endif\n');
fprintf(fid, '        angle_offset = divide_round_nearest(\n');
fprintf(fid, '            pulse_offset * PENDULUM_LUT_STEP_CDEG, pulse_span);\n');
fprintf(fid, '        *pipe_cdeg = (int16_t)(PENDULUM_LUT_MIN_CDEG +\n');
fprintf(fid, '            (int32_t)index * PENDULUM_LUT_STEP_CDEG + angle_offset);\n');
fprintf(fid, '        return true;\n');
fprintf(fid, '    }\n');
fprintf(fid, '    return false;\n');
fprintf(fid, '}\n');

clear cleanup;
end

%% Emit the project's standard documentation block for generated C code.
function write_c_function_comment(fid, brief, parameters, retval, details)
fprintf(fid, '/**\n');
fprintf(fid, '************************************************************************\n');
fprintf(fid, '* @brief      %s\n', brief);
fprintf(fid, '* @param      %s\n', parameters);
fprintf(fid, '* @retval     %s\n', retval);
fprintf(fid, '* @details    %s\n', details);
fprintf(fid, '************************************************************************\n');
fprintf(fid, '**/\n');
end
