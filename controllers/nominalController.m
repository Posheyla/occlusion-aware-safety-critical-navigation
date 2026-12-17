
function [uNom, vDes, positionError] = ...
    nominalController(x, goal, P)

    %% State
    p = x(1:2);
    v = x(3:4);

    goal = goal(:);

    %% Position error
    positionError = goal - p;

    %% Desired velocity
    vDes = P.kPosition * positionError;

    %% Velocity saturation
    speed = norm(vDes);

    if speed > P.vMax
        vDes = P.vMax * vDes / speed;
    end

    %% Nominal acceleration
    uNom = P.kVelocity * (vDes - v);

    %% Acceleration saturation
    acceleration = norm(uNom);

    if acceleration > P.aMax
        uNom = P.aMax * uNom / acceleration;
    end

end
