function P = parameters()

    %% Simulation
    P.dt = 0.05;
    P.Tsim = 60;

    %% Robot
    P.rRobot = 0.40;
    P.vMax = 0.60;
    P.vNominal = 0.40;
    P.aMax = 1.00;
    
    %% Nominal controller
    P.kPosition = 1.0;
    P.kVelocity = 2.0;
    
    P.goalTolerance = 0.10;
    P.velocityTolerance = 0.03;

    %% Low-level velocity tracking controller

    P.motorMaxTorque = 100.0;
    
    P.enableVelocityPI = true;
    
    P.KpVelocityPI = 0.5;
    P.KiVelocityPI = 2.0;
    
    P.integralVelocityLimit = 0.15;
    
    P.vCommandMax = 0.80;

    %% LiDAR
    P.lidarRange = 5.0;
    P.fov = 360;

    %% Hidden dynamic obstacles
    P.vObsMax = 0.8;
    P.rObstacle = 0.35;

    %% Original OcclusionCBF parameters
    P.Tbackup = 1.00;
    P.dtBackup = 0.05;

    P.kappa = 10.0;
    P.kappaScenario = 10.0;

    P.kpBackup = 5.724752905909391;
    P.kdBackup = 0.44174267659711325;

    P.maxActiveOcclusions = 15;

    P.scenarioWeightMode = 'barrier_unexpand';
    P.backupMode = 'strict';
    P.rolloutMode = 'common';
    P.frontNormalMode = 'los';
    P.selectionMode = 'h_tilde';
    P.terminalMode = 'all';
    P.terminalResidualMode = 'off';
    P.terminalSlackWeight = 0;
    P.failureFallbackMode = 'state_safe';

    P.rhoT = 'auto';

    %% Provisional CBF gain
    P.gammaCBF = 1.0;

    %% Visible obstacles

    P.enableVisibleHOCBF = true;
    
    P.hocbfAlpha1 = 0.5;
    P.hocbfAlpha2 = 1.0;
    
    P.cbfBeta = 1.01;

    
    %% Omnirob identified kinematics

    root = fileparts(mfilename('fullpath'));
    calibrationFile = fullfile(root, 'wheelCalibration.mat');

    if isfile(calibrationFile)

        % Load full-precision calibration
        calibration = load(calibrationFile, 'K', 'J');

        P.Kwheel = calibration.K;
        P.Jwheel = calibration.J;

        fprintf('Wheel calibration loaded successfully.\n');

    else

        % Previously identified forward kinematics
        P.Kwheel = [
            -0.0302, -0.0284,  0.0290,  0.0295;
            -0.0256,  0.0256,  0.0306, -0.0310;
            -0.0542, -0.0512, -0.0529, -0.0500
        ];

        % Compute inverse kinematics
        P.Jwheel = pinv(P.Kwheel);

        fprintf('Using identified wheel calibration matrix.\n');

    end

    P.wheelMaxSpeed = 10.0;

    %% Motion testing
    P.testVelocity = 0.20;
    P.testOmega = 0.30;
    %% Backup reference speed
    P.vBackup = 0.40;
    P.aComponentMax = P.aMax/sqrt(2);

end

