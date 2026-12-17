
function [x, yaw, omega] = readRobotState(sim, H)

    %% Position in world frame
    p = sim.getObjectPosition(H.robot, -1);
    p = toNumeric(p);

    %% Orientation in world frame
    orientation = sim.getObjectOrientation(H.robot, -1);
    orientation = toNumeric(orientation);

    yaw = orientation(3);

    %% Linear and angular velocities
    [linearVel, angularVel] = sim.getObjectVelocity(H.robot);

    linearVel = toNumeric(linearVel);
    angularVel = toNumeric(angularVel);

    %% Double Integrator state
    x = [
        p(1);
        p(2);
        linearVel(1);
        linearVel(2)
    ];

    omega = angularVel(3);

end

%% Helper function
function v = toNumeric(v)

    if iscell(v)
        v = cell2mat(v);
    end

    v = double(v(:));

end
