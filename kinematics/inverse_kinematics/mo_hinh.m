function [robot, configuration] = mo_hinh(servoAngles)
% MO_HINH View the CAD linkage and move only the 12 servo axes.
% MO_HINH(angles) returns a synchronized pose. Angles are in degrees, with
% Joint1, Joint2, and Joint3 in the rows and RF, LF, RB, and LB in the columns.

kinematics = fileparts(fileparts(mfilename('fullpath')));
root = fileparts(kinematics);
urdf = fullfile(root, 'URDF_1', 'urdf', 'quadruped_cad.urdf');
solver = fullfile(kinematics, 'sync_linkage.py');
robot = importrobot(urdf, 'MeshPath', {root}, 'DataFormat', 'struct');
configuration = homeConfiguration(robot);

legs = {'RF', 'LF', 'RB', 'LB'};
inputNames = cell(3, numel(legs));
for leg = 1:numel(legs)
    for servo = 1:3
        inputNames{servo, leg} = sprintf('Joint%d_%s', servo, legs{leg});
    end
end

if ispc
    python = 'python';
else
    python = 'python3';
end
command = sprintf('%s -B "%s" --urdf "%s" --degrees', python, solver, urdf);
if nargin
    validateattributes(servoAngles, {'numeric'}, {'real', 'finite', 'size', [3 numel(legs)]});
    configuration = solvePose(servoAngles);
    return
end
angles = zeros(3, numel(legs));
configuration = solvePose(angles);

window = figure('Name', 'Truyền động chân Quadruped', 'NumberTitle', 'off');
ax = axes(window, 'Position', [0.34 0.1 0.63 0.84], 'Tag', 'LinkageAxes');
show(robot, configuration, 'Parent', ax, 'Visuals', 'on', 'Collisions', 'off', 'Frames', 'off');
view(ax, 125, 22);
axis(ax, 'equal');
grid(ax, 'on');

legMenu = uicontrol(window, 'Style', 'popupmenu', 'Units', 'normalized', ...
    'Position', [0.03 0.86 0.26 0.06], 'String', {'Trước phải', 'Trước trái', 'Sau phải', 'Sau trái'}, ...
    'Tag', 'LegSelector', 'Callback', @refreshControls);
labels = {'Hông', 'Đùi', 'Servo gối'};
sliders = gobjects(1, 3);
readouts = gobjects(1, 3);
for servo = 1:3
    top = 0.78 - (servo - 1) * 0.15;
    readouts(servo) = uicontrol(window, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.03 top 0.26 0.04], 'HorizontalAlignment', 'left');
    sliders(servo) = uicontrol(window, 'Style', 'slider', 'Units', 'normalized', ...
        'Position', [0.03 top - 0.05 0.26 0.035], 'Tag', sprintf('Servo%d', servo), ...
        'UserData', servo, 'Callback', @moveServo);
end
uicontrol(window, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.03 0.29 0.26 0.07], 'String', 'Đặt tất cả khớp về 0°', ...
    'Tag', 'ResetPose', 'Callback', @(~, ~) renderPose(zeros(size(angles))));
status = uicontrol(window, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.03 0.1 0.26 0.15], 'HorizontalAlignment', 'left', 'Tag', 'LinkageStatus');
refreshControls();

    function solved = solvePose(requested)
        args = cell(1, numel(inputNames));
        for k = 1:numel(inputNames)
            args{k} = sprintf('%s=%.12g', inputNames{k}, requested(k));
        end
        [code, output] = system([command ' ' strjoin(args, ' ') ' 2>&1']);
        if code ~= 0
            error('mo_hinh:Solver', '%s', strtrim(output));
        end
        state = jsondecode(output);
        solved = configuration;
        [found, order] = ismember({solved.JointName}, state.name);
        if ~all(found)
            error('mo_hinh:JointNames', 'Bộ tính góc trả về thiếu khớp của mô hình.');
        end
        for k = 1:numel(solved)
            solved(k).JointPosition = state.position(order(k));
        end
    end

    function refreshControls(~, ~)
        leg = legMenu.Value;
        jointNames = cellfun(@(body) body.Joint.Name, robot.Bodies, 'UniformOutput', false);
        for k = 1:numel(sliders)
            body = robot.Bodies{strcmp(jointNames, inputNames{k, leg})};
            limits = rad2deg(body.Joint.PositionLimits);
            set(sliders(k), 'Min', limits(1), 'Max', limits(2), 'Value', angles(k, leg));
            readouts(k).String = sprintf('%s  %.1f°', labels{k}, angles(k, leg));
        end
    end

    function moveServo(slider, ~)
        requested = angles;
        requested(slider.UserData, legMenu.Value) = slider.Value;
        renderPose(requested);
    end

    function renderPose(requested)
        try
            solved = solvePose(requested);
            show(robot, solved, 'Parent', ax, 'Visuals', 'on', 'Collisions', 'off', ...
                'Frames', 'off', 'PreservePlot', false, 'FastUpdate', true);
            configuration = solved;
            angles = requested;
            status.String = '';
        catch err
            status.String = err.message;
        end
        refreshControls();
    end
end
