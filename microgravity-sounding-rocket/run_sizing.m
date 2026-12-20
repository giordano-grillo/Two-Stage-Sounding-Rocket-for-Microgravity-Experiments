%% muExpress sounding rocket: subsystem sizing
% Launch Systems, Politecnico di Milano, A.Y. 2022-23 (team project)
%
% Sizes propulsion (CEA + rod-and-tube grain internal ballistics), structure,
% payload bay, fins, and the mass, centre of gravity and inertia history of
% both stages. Results are saved in data/*.mat and read by run_nominal_flight.m.
%
% The final design data are already in data/, so this script is needed only
% to change the design. It requires NASA CEA (FCEA2.exe, thermo.lib and
% trans.lib in the cea/ folder, Windows), the Aerospace Toolbox (atmoscoesa)
% and the Optimization Toolbox (fsolve).

clc; close all; clear;
root = fileparts(mfilename('fullpath'));
cd(root);
addpath(fullfile(root, 'src'), fullfile(root, 'src', 'third_party'), ...
        fullfile(root, 'data'), fullfile(root, 'model'));

%% Inputs from the CAD model (SolidWorks)
Inozz1   = 297609369.35e-3; %  [kg mm^2] Inertia of the first stage nozzle 
Inozz2   = 173471137.73e-3; %  [kg mm^2] Inertia of the second stage nozzle
Ifaring  = 347232484.07e-3; %  [kg mm^2] Inertia of fairing shell
m_wing1  = 1186.02e-3;      %  [kg] Mass of first stage wing
IxxWing1 = 25572435.83e-3;  %  [kg mm^2] Trasversal inertia of first stage wing
IzzWing1 = 43929378.57e-3;  %  [kg mm^2] Perpendicular inertia of first stage wing
m_wing2  = 656.63e-3;       %  [kg] Mass of first stage wing
IxxWing2 = 9252936.62e-3;   %  [kg mm^2] Trasversal inertia of second stage wing
IzzWing2 = 13716673.15e-3;  %  [kg mm^2] Perpendicular inertia of second stage wing

%% Sizing PRP

% Constants
alCon = 45;  % [deg] convergent alpha
alDiv = 15;  % [deg]  divergent alpha
Ru = 8.31446261815324; % [J/(K mol)]
nozzLosses = 1.0;

R0 = 170; % External grain radius

% First stage
Pc1 = 1.5     ;        % [MPa] Initial chamber pressure 
F1  = 43;       % [kN] design thrust
ImTot1 = 980;   % [kNs] Total impulse
[~, ~, Pe1, ~] = atmoscoesa(0); % Exit pressure
Pe1 = Pe1*1e-6;  % [Pa2MPa]          
ID1 = "2.1";    % ID of propellant, look in CEArun.m for details

% Second stage
Pc2 = 1.5;         % [MPa] Initial chamber pressure 
F2  = 16.5;        % [kN] design thrust
ImTot2 = 360;    % [kNs] Total impulse
[~, ~, Pe2, ~] = atmoscoesa(13e3); % Exit pressure
Pe2 = Pe2*1e-6;   % [Pa2MPa]      
ID2 = "2.1";     % ID of propellant, look in CEArun.m for details

% Sizing function
sizingPRP(Ru, R0, alCon, alDiv, Pe1, F1, ImTot1, Pc1, ID1, Inozz1, ...
                                Pe2, F2, ImTot2, Pc2, ID2, Inozz2, nozzLosses);

%% Sizing STR
m0Guess  = 1100; % Mass of the baseline

rhoCarb = 1.760e-6;% [kg/mm^3] Carbon laminate density
% Thermal protection mass cfr   
ablation_ratio = 0.015; % mm/s 
t_burn_marginated = 66; % A sizing time for the thickness, 
                        % not an actual time, just need to be higher that 
                        % highest time of burn among stages
rhoAblator = 9.3e-7; % kg/mm^3

% Interstage cfr SatCatalog_-_RUAG_-_PAS_381S_15_in_-_Datasheet
mInterstage = 3.7; % [kg] 
LInterstage = 80;   

%  Length of avionics bay, random number
LAvionics = 400; %[mm]

% Structural thickness from the composite structure analysis
thickStr = 1.4; %[mm] 

% Sizing function
sizingSTR(R0, m0Guess, ablation_ratio, rhoAblator, t_burn_marginated, ...
    mInterstage, LInterstage, LAvionics, thickStr, rhoCarb);

%% Sizing PLD
m_Scientific = 30; %Scientific mass of payload
m_payload = 50;
x_nose = 900;
R_blunt = 0.05*x_nose;

% Sizing function
sizingPLD(R0, m_Scientific, x_nose, R_blunt, Ifaring, m_payload);

%% Sizing AERO
%assumed data
k_int        = 1.25; %interference factor
cd_n         = 0.52; %cd due to normal force on the body
eta          = 1; 
CN_alfa_body = 2; %1/rad

% first stage wing
N_fins1 = 2; %no of double fins
cr1    = 620;  % mm, root chord 
ct1    = 250; %mm, tip chord
b1     = 900; %mm, span of the 2 fins
delta_fin1 = 0.6; %deg, sectional angle of fin

% second stage wing
N_fins2 = 2; %no of double fins
cr2     = 500;  % mm, root chord 
ct2     = 200; %mm, tip chord
b2      = 600; %mm, span of the 2 fins
delta_fin2 = 1.0; %deg, sectional angle of fin

% Sizing function
sizingAERO(k_int, cd_n, eta, CN_alfa_body, N_fins1, cr1, ct1, b1,...
           delta_fin1, m_wing1, IxxWing1, IzzWing1, N_fins2, cr2, ct2, b2,...
           delta_fin2, m_wing2, IxxWing2, IzzWing2)

%% Sizing CG-Inertia
 sizingCgInertia(R0, m_payload)
ylabel('Inertia [$kg\ mm^2$]')