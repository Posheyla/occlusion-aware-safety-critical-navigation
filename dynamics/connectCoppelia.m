
function [sim, H, client] = connectCoppelia()

    apiPath = [ ...
        'C:\Program Files\CoppeliaRobotics\' ...
        'CoppeliaSimEdu\programming\' ...
        'zmqRemoteApi\clients\matlab'];

    addpath(apiPath);

    %% ZeroMQ connection
    client = RemoteAPIClient();
    sim = client.require('sim');

    fprintf('Connected to CoppeliaSim.\n');

    %% Robot
    H.robot = sim.getObject('/Omnirob');

    %% Wheel motors
    H.motors = zeros(4,1);

    H.motors(1) = sim.getObject( ...
        '/Omnirob/frontJoint/frontLink/FLwheel_motor');

    H.motors(2) = sim.getObject( ...
        '/Omnirob/frontJoint/frontLink/FRwheel_motor');

    H.motors(3) = sim.getObject( ...
        '/Omnirob/RRwheel_motor');

    H.motors(4) = sim.getObject( ...
        '/Omnirob/RLwheel_motor');

    %% LiDAR sensors
    H.lidar0 = sim.getObject('/Omnirob/SickS300[0]');
    H.lidar1 = sim.getObject('/Omnirob/SickS300[1]');

    %% Environment
    H.bill = sim.getObject('/Bill');
    H.building = sim.getObject('/building');

    %% Print handles
    fprintf('Robot: %d\n', H.robot);

    fprintf('Wheel motors: ');
    fprintf('%d ', H.motors);
    fprintf('\n');

    fprintf('LiDAR 0: %d\n', H.lidar0);
    fprintf('LiDAR 1: %d\n', H.lidar1);
    fprintf('Bill: %d\n', H.bill);
    fprintf('Building: %d\n', H.building);

end
