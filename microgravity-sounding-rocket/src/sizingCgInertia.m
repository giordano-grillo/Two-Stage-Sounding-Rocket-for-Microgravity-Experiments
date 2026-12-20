function sizingCgInertia(R0, Mpay)

% Script to calculate rocket cg position and inertia during the flight
% All measures are in mm from the tip of the rocket
% What is missing:
% Nozzles features (shape, inertia)
eng1    = load("data/Eng1.mat");
eng2    = load("data/Eng2.mat");
strM    = load("data/STRmass.mat");
strdim  = load("data/STRsize.mat");
pld     = load("data/Payload.mat");
win1    = load("data/aero1stage.mat");
win2    = load("data/aero2stage.mat");



set(0, 'defaultTextInterpreter', 'Latex')
set(0, 'defaultAxesTickLabelInterpreter', 'Latex')
set(0, 'defaultFigureColormap',turbo(256));
% set(0, 'defaultAxesXMinorGrid', 'on');
% set(0, 'defaultAxesYMinorGrid', 'on');
set(0, 'defaultAxesFontName', 'Palatino Linotype', 'defaultTextFontName', 'Palatino Linotype');
set(0, 'defaultSurfaceEdgeAlpha', 0.3);
set(0, 'defaultLineLineWidth', 2);
set(0, 'defaultFigureColor', [1; 1; 1]);
set(0, 'defaultAxesColor', 'none');
set(0,'DefaultAxesFontSize',16);
set(0, 'defaultLegendInterpreter', 'latex');
set(0, 'defaultConstantLineFontSize', 16);

%% Preprocessing
Mrod1  = eng1.Lg * pi * eng1.Ri^2 * eng1.rhoProp;
Mtube1 = eng1.Lg * pi * (R0^2 - eng1.Ro^2) * eng1.rhoProp;

Mrod2  = eng2.Lg * pi * eng2.Ri^2 * eng2.rhoProp;
Mtube2 = eng2.Lg * pi * (R0^2 - eng2.Ro^2) * eng2.rhoProp;

% Rocket Radii

R1 = R0 + strdim.thermThick;
R2 = R1 + strdim.thickStr;

%% INERTIA AND CG
% List of items
% --- PAYLOAD 
% 1 - nosecone
% 2 - payload
% 3 - avionics
% --- II Stage
% 4 - interstage2
% 5 - liner2
% 6 - thermal2
% 7 - tube2
% 8 - rod2
% 9 - wing2
% 10 - nozzle2
% --- I Stage
% 11 - interstage1
% 12 - liner1
% 13 - thermal1
% 14 - tube1
% 15 - rod1
% 16 - wing2
% 17 - nozzle1

massVec = [pld.m_fairing; Mpay; strM.mAvionics; ...
    strM.mInterstage; strM.mstr2; strM.mablator2; Mtube2; Mrod2; win2.m_wing*4; eng2.mNozz; ...
    strM.mInterstage; strM.mstr1; strM.mablator1; Mtube1; Mrod1; win1.m_wing*4; eng1.mNozz];
RoVec = [0; R0; R2; ...
    R2; R2; R1; R0; eng2.Ri; R2; R1;...
    R2; R2; R1; R0; eng1.Ri; R2; R1];
RiVec = [0; 0; 0; ...
    R1; R1; R0; eng2.Ro; 0; 0; 0; ...
    R1; R1; R0; eng1.Ro; 0; 0; 0];
LVec = [pld.L_fairing;pld.L_cylinder; strdim.LAvionics; ...
      strdim.LInterstage; strdim.Lstr2; eng2.Lg; eng2.Lg; eng2.Lg; win2.yc; eng2.Ln;
      strdim.LInterstage; strdim.Lstr1; eng1.Lg; eng1.Lg; eng1.Lg; win1.yc; eng1.Ln];
IVec = [pld.Ifaring; 0; 0; ...
        0; 0; 0; 0; 0; 2*(win2.IxxWing + win2.IzzWing); eng2.Inozz; ...
        0; 0; 0; 0; 0; 2*(win1.IxxWing + win1.IzzWing); eng1.Inozz];
x0Vec = [0; pld.L_ogive; %payload
         pld.L_fairing; % avionics
         pld.L_fairing + LVec(3); % intestageII
         pld.L_fairing + sum(LVec(3:4)); %linerII
         pld.L_fairing + sum(LVec(3:5)) - LVec(6); %ThermalII
         pld.L_fairing + sum(LVec(3:5)) - LVec(6); %TubeII
         pld.L_fairing + sum(LVec(3:5)) - LVec(6); %RodII
         pld.L_fairing + sum(LVec(3:5)); %WingII
         pld.L_fairing + sum(LVec(3:5)); %NozzleII
         pld.L_fairing + sum(LVec(3:5)); %InterstageI
         pld.L_fairing + sum(LVec([3:5,11])); %LinerI
         pld.L_fairing + sum(LVec([3:5,11:12])) - LVec(13); %ThermalI
         pld.L_fairing + sum(LVec([3:5,11:12])) - LVec(13); %TubeI
         pld.L_fairing + sum(LVec([3:5,11:12])) - LVec(13); %RodI
         pld.L_fairing + sum(LVec([3:5,11:12])); %WingI
         pld.L_fairing + sum(LVec([3:5,11:12]))]; %NozzleI
x_cgvec = [pld.x_CG_fairing; 0; 0; ...
        0; 0; 0; 0; 0; x0Vec(9)  + win2.xc; x0Vec(10) + eng2.x_cg_nozz; ...
        0; 0; 0; 0; 0; x0Vec(16) + win1.xc; x0Vec(17) + eng1.x_cg_nozz];

tiledlayout(3, 1)
%% First Stage

N = 5;
idxsg1 = [14, 15]; % first tube and rod indeces
idxw1  = [9, 16]; % wings indeces
nexttile
[x_cg1, Ixx1, M1] = rigidModel(eng1.Ri, massVec, RoVec, RiVec, LVec, x0Vec, ...
                                 x_cgvec, IVec, idxsg1, idxw1, N, eng1.rhoProp, ...
                                 pld.ogiveFun, eng1.funNoz, eng2.funNoz, win1.pol, win2.pol);


%% Second Stage
massVec = massVec(1:10);
RiVec   = RiVec(1:10);
RoVec   = RoVec(1:10);
LVec    = LVec(1:10);
x0Vec   = x0Vec(1:10);
IVec    = IVec(1:10);
x_cgvec = x_cgvec(1:10);
idxsg2   = [7, 8];
idxw2  = 9; % wings index

nexttile
[x_cg2, Ixx2, M2] = rigidModel(eng2.Ri, massVec, RoVec, RiVec, LVec, x0Vec, ...
                                x_cgvec, IVec, idxsg2,idxw2, N, eng2.rhoProp,...
                                pld.ogiveFun, eng1.funNoz, eng2.funNoz, win1.pol, win2.pol);

%% Payload
massVec = massVec(1:3);
RiVec   = RiVec(1:3);
RoVec   = RoVec(1:3);
LVec    = LVec(1:3);
x0Vec   = x0Vec(1:3);
IVec    = IVec(1:3);
x_cgvec = x_cgvec(1:3);
N = 0;
nexttile
[x_cg3, Ixx3, M3] = rigidModel(0, massVec, RoVec, RiVec, LVec, x0Vec,...
                     x_cgvec, IVec, [], [], N, eng2.rhoProp, pld.ogiveFun, ...
                     eng1.funNoz, eng2.funNoz, win1.pol, win2.pol);

figure
plot(M1, x_cg1, 'x-'); hold on; grid on
plot(M2, x_cg2, 'x-')
plot(M3, x_cg3, 'x-')
xlabel('Mass [kg]'); ylabel('$x_{CG}$ [mm]')

figure
plot(M1, Ixx1, 'x-'); hold on; grid on
plot(M2, Ixx2, 'x-')
plot(M3, Ixx3, 'x-')
xlabel('Mass [kg]'); ylabel('Inertia [kg$mm^2$]')

% Flipping values bc simulunk wants increasing values
M1 = flip(M1);
M2 = flip(M2);
x_cg1 = flip(x_cg1);
x_cg2 = flip(x_cg2);
Ixx1 = flip(Ixx1);
Ixx2 = flip(Ixx2);

%% Save variables
timestamp = matId('STRIxxCg');

save('data/IxxCg', "timestamp", "timestamp", "x_cg1", "Ixx1", "M1", ...
    "x_cg2", "Ixx2", "M2", "x_cg3", "Ixx3");

end