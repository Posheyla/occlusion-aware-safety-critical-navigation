

function wheelVel = setOmnirobVelocity( ...
    sim, H, P, vWorld, omega)

    %% Ensure column vector
    vWorld = double(vWorld(:));

    %% Read current orientation
    [~, yaw, ~] = readRobotState(sim, H);

    %% World-to-body transformation
    Rwb = [
         cos(yaw), sin(yaw);
        -sin(yaw), cos(yaw)
    ];

    vBody = Rwb * vWorld;

    %% Desired body velocity
    nuDesired = [
        vBody(1);
        vBody(2);
        omega
    ];

    %% Identified inverse kinematics
    wheelVel = P.Jwheel * nuDesired;

    %% Wheel speed saturation
    peakSpeed = max(abs(wheelVel));

    if peakSpeed > P.wheelMaxSpeed

        wheelVel = wheelVel * ...
            (P.wheelMaxSpeed / peakSpeed);

    end

    %% Send commands to CoppeliaSim
    for i = 1:4

        sim.setJointTargetVelocity( ...
            H.motors(i), wheelVel(i));

    end

end
