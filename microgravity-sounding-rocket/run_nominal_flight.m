%% muExpress sounding rocket: nominal flight simulation
% Launch Systems, Politecnico di Milano, A.Y. 2022-23 (team project)
%
% Loads the design data (data/*.mat), builds the settings structure used by
% the Simulink model, runs the 3-DoF flight simulation from the launch rail
% to splashdown, and plots the flight parameters.
%
% Requires Simulink and the Aerospace Blockset/Toolbox (COESA atmosphere).

clc; clear;
root = fileparts(mfilename('fullpath'));
cd(root);
addpath(fullfile(root, 'src'), fullfile(root, 'src', 'third_party'), ...
        fullfile(root, 'data'), fullfile(root, 'model'));

eng1    = load("Eng1.mat"); 
eng2    = load("Eng2.mat");
finsst1 = load("aero1stage.mat");
finsst2 = load("aero2stage.mat");
aercoef = load("aerocoeff.mat");
IxxCg   = load("IxxCg.mat");
Pld     = load("Payload");
strM    = load("STRmass.mat");
strdim  = load("STRsize.mat");
rcs     = load("DrogueSupersonicCd_M.mat");


%% Initializing setting variables for the simulation

% universal constants
settings.constant.g = 9.81; %m/s^2
settings.constant.mugrav = 398600e9; %m^3/s^2
settings.constant.Earthradius = 6356.766e3; %m
settings.constant.Ru = 8.31446261815324; % J/(K mol)
settings.constant.rho0 = 1.225; %kg/m^3
settings.constant.upperAtmo = 86000; %[m] altitude to switch to the upper atmosphere

% first stage
settings.stage1.ms = strM.mInert1 + finsst1.m_wing*4;       % kg
settings.stage1.mp = eng1.mprop;                            % kg
settings.stage1.m1 = settings.stage1.mp + settings.stage1.ms;
settings.stage1.pc = eng1.p*1e6;                            % Pa
settings.stage1.t  = eng1.t;                                % s
settings.stage1.At = eng1.At*1e-6;                          % m^2
settings.stage1.Ae = eng1.Ae*1e-6;                          % m^2
settings.stage1.cstar = eng1.cstar;                         % m/s
settings.stage1.k = eng1.k; 
settings.stage1.Mm = eng1.Mm;
settings.stage1.Tc = eng1.Tc;                               % K
settings.stage1.pepc = eng1.pepc; 
settings.stage1.ve = eng1.Ve;                               % m/s
settings.stage1.tburn = eng1.t(end);                        % s
settings.stage1.MassKey = IxxCg.M1;                         % kg
settings.stage1.cgKey   = IxxCg.x_cg1*1e-3;                 % m
settings.stage1.Ixx     = IxxCg.Ixx1*1e-6;                 % kgm^2
settings.stage1.l = strdim.Loverall1*1e-3;                 % m
settings.stage1.d = strdim.De*10^(-3);                      % m
settings.stage1.lam = eng1.divLoss;
settings.stage1.Nl = eng1.nozzLosses;

% second stage
settings.stage2.delay = 0.5;                                % s
settings.stage2.ms = strM.mInert2 + finsst2.m_wing*4;       % kg
settings.stage2.mp = eng2.mprop;                            % kg
settings.stage2.m1 = settings.stage2.mp + settings.stage2.ms; % kg
settings.stage2.pc = eng2.p*1e6;                            % ??
settings.stage2.t  = eng2.t;                                % s
settings.stage2.At = eng2.At*1e-6;                          % m^2
settings.stage2.Ae = eng2.Ae*1e-6;                          % m^2
settings.stage2.cstar = eng2.cstar;                         % m/s
settings.stage2.k = eng2.k; 
settings.stage2.Mm = eng2.Mm;
settings.stage2.Tc = eng2.Tc;                               % K
settings.stage2.pepc = eng2.pepc; 
settings.stage2.ve = eng2.Ve;                               % m/s
settings.stage2.tburn = eng2.t(end);                        % s
settings.stage2.MassKey = IxxCg.M2 + settings.stage1.ms;    % kg
settings.stage2.cgKey   = IxxCg.x_cg2*1e-3;                 % m 
settings.stage2.Ixx     = IxxCg.Ixx2*1e-6;                  % kgm^2 
settings.stage2.l = strdim.Loverall2*1e-3;                  % m 
settings.stage2.d = strdim.De*1e-3;                         % m
settings.stage2.lam = eng2.divLoss;
settings.stage2.Nl = eng2.nozzLosses;

% payload
settings.payload.sepDelay = 30; %s
settings.payload.mpay = Pld.m_payload_empty + Pld.m_payload;          % kg
settings.payload.S = ((strdim.De)/2000)^2*pi;              % m^2
settings.payload.Cd = 2.2; % Trial value
settings.payload.Ixx = IxxCg.Ixx3*1e-6; 
settings.payload.Cg = IxxCg.x_cg3*1e-3;                  % m only ogive
settings.payload.Lpayload = Pld.L_payload*1e-3;         % m total length of payload bay
settings.payload.Lnosecone = Pld.L_ogive*1e-3;          % m 
settings.payload.Dnosecone = strdim.De*1e-3;             % m 
settings.payload.S_nosecone = Pld.S_ogive*1e-6;    % m^2
settings.payload.noseArea = Pld.A_blunt*1e-6; % m^2
settings.payload.AcrossOgive = 2*Pld.Aogive*1e-6;
settings.payload.ld_Nosecone = settings.payload.Lnosecone / settings.stage1.d;
settings.payload.ld_Payload = settings.payload.Lpayload / settings.stage1.d;
settings.payload.plantform = settings.stage1.d*(settings.payload.Lpayload...
    - settings.payload.Lnosecone)+settings.payload.AcrossOgive;

% overall 
settings.overall.launchMass = settings.stage1.m1 + settings.stage2.m1 + ...
                                settings.payload.mpay;      % kg
settings.overall.length = settings.stage1.l + settings.stage2.l - eng2.Ln*1e-3 + ...
                                settings.payload.Lpayload; % m
settings.overall.d_rocket = settings.stage1.d;              % m


% launch site
settings.launchrail.angle= deg2rad(87); % rad
settings.launchrail.height= 12;  %from MOROBA   % m

% Drogue parachute HEMISFLOW
settings.drogue.D = 0.90;                                   % m
settings.drogue.S = (settings.drogue.D/2)^2 * pi;           %m^2
settings.drogue.n = 8; 
settings.drogue.m = 1;
settings.drogue.Cx = 1.05;
settings.drogue.MaxAlt = 30e3;                              % m
settings.drogue.MaxM  = 2.5; 
settings.drogue.Cdkey = rcs.HemislfloBB_Cd;
settings.drogue.Mkey  = rcs.HemislfloBB_M;

% Main parachute RINGSAIL   
settings.main.eta = 0.23;
settings.main.n1 = 7;
settings.main.n2 = 2;
settings.main.m1 = 0.4;
settings.main.m2 = 1.0;
settings.main.Cx = 1.3;
settings.main.Cd = 0.9;
settings.main.dtReef = 20;                                 % s
settings.main.MaxAlt = 1.0e3;                               % m
settings.main.MaxM = 0.5;
settings.main.v0 = 9;
settings.main.S = 2*settings.constant.g*settings.payload.mpay /...
                    settings.constant.rho0 / ...
                    settings.main.v0^2 / settings.main.Cd;
settings.main.D = sqrt(settings.main.S/pi)*2;

% aerodynamics geometry variables, for first stage
settings.aeroFS.N_fin = finsst1.N_fins;
settings.aeroFS.s_fin = finsst1.s_fin*10^(-6);             % m^2
settings.aeroFS.ar_fin = finsst1.ar_fin;
settings.aeroFS.b_fin = finsst1.b*10^(-3);                 % m
settings.aeroFS.cmac_fin = finsst1.c_mac*10^(-3);          % m
settings.aeroFS.cr_fin = finsst1.cr*10^(-3);               % m
settings.aeroFS.ct_fin = finsst1.ct*10^(-3);               % m
settings.aeroFS.cr_delta_fin = deg2rad(finsst1.delta_fin); % rad
settings.aeroFS.cr_lambda_le = deg2rad(finsst1.lambda_le); % rad
settings.aeroFS.thick_fin = finsst1.t*10^(-3);             % m !they are huge
settings.aeroFS.tr_fin = finsst1.tr;
settings.aeroFS.x_LE = settings.overall.length - eng1.Ln*1e-3 - settings.aeroFS.cr_fin; % m
settings.aeroFS.ld =  settings.overall.length/settings.overall.d_rocket;
settings.aeroFS.plantform = settings.overall.d_rocket*(settings.overall.length...
    -settings.payload.Lnosecone)+settings.payload.AcrossOgive;

% aerodynamics geometry variables, for second stage
settings.aeroSS.N_fin = finsst2.N_fins;
settings.aeroSS.s_fin = finsst2.s_fin*10^(-6);             % m^2
settings.aeroSS.ar_fin = finsst2.ar_fin;
settings.aeroSS.b_fin = finsst2.b*10^(-3);                 % m 
settings.aeroSS.cmac_fin = finsst2.c_mac*10^(-3);          % m
settings.aeroSS.cr_fin = finsst2.cr*10^(-3);               % m
settings.aeroSS.ct_fin = finsst2.ct*10^(-3);               % m
settings.aeroSS.cr_delta_fin = deg2rad(finsst2.delta_fin); % rad
settings.aeroSS.cr_lambda_le = deg2rad(finsst2.lambda_le); % rad
settings.aeroSS.thick_fin = finsst2.t*10^(-3);             % m
settings.aeroSS.tr_fin = finsst2.tr;
settings.aeroSS.x_LE = settings.payload.Lpayload + settings.stage2.l - eng2.Ln*1e-3 -settings.aeroSS.cr_fin;   % m
settings.aeroSS.ld = (settings.payload.Lpayload+ settings.stage2.l)/settings.overall.d_rocket;
settings.aeroSS.plantform = settings.overall.d_rocket*(settings.stage2.l ...
    + settings.payload.Lpayload - settings.payload.Lnosecone)+settings.payload.AcrossOgive;
%aerodynamics constants
settings.aerocoef.CN_alfa_body = aercoef.CN_alfa_body;
settings.aerocoef.cd_n = aercoef.cd_n;
settings.aerocoef.eta = aercoef.eta;
settings.aerocoef.k_int = aercoef.k_int;

% initial state of simulation: x,y, gamma, vx,vy, gamma_dot, total wet mass

settings.constant.y0 = [0;0; settings.launchrail.angle; 0; 0; 0;...
                                    settings.overall.launchMass];
% 
out = sim("trajectory_sim.slx");
flightPostProcessing(out, settings);