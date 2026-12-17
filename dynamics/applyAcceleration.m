
function [vCmd, wheelVel] = ...
    applyAcceleration(sim, H, P, x, u, yawRef)

    %% Current measured velocity
    v = x(3:4);

    %% Integrate acceleration
    vCmd = v + P.dt * u(:);

    %% Velocity saturation
    speed = norm(vCmd);

    if speed > P.vMax
        vCmd = P.vMax * vCmd / speed;
    end

    %% Maintain robot orientation
    [~, yaw, ~] = readRobotState(sim, H);

    yawError = atan2( ...
        sin(yawRef - yaw), ...
        cos(yawRef - yaw));

    kYaw = 2.0;
    omegaMax = 0.5;

    omegaCmd = kYaw * yawError;

    omegaCmd = max(-omegaMax, ...
        min(omegaMax, omegaCmd));

    %% Send velocity command
    wheelVel = setOmnirobVelocity( ...
        sim, H, P, vCmd, omegaCmd);

end
