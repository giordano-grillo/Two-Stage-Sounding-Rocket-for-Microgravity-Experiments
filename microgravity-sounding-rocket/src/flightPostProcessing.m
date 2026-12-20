function flightPostProcessing(outData, settings)
close all
% data/ is added to the path by the run_*.m scripts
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
set(0, 'defaultFigureColor', [38, 37, 36]/255)
set(0, 'DefaultAxesXColor', 'w')
set(0, 'DefaultAxesYColor', 'w')
set(0, 'defaultConstantLineColor', 'w')
set(0, 'defaultLegendTextColor', 'w')
set(0, 'defaultLegendColor', [38, 37, 36]/255)
set(0, 'defaultAxesGridColor', 'w')

% Extracting data
timeVec = outData.tout;

DragForce       = squeeze(outData.Aero.D.Data);
LiftForce       = squeeze(outData.Aero.L.Data);
CP_position     = squeeze(outData.Aero.X_CPvec.Data);
CD              = squeeze(outData.Aero.CD.Data);
CN              = squeeze(outData.Aero.CN.Data);

states = squeeze(outData.EOM.States.Data);
acc    = squeeze(outData.EOM.a.Data);
% massTrue = squeeze(outData.EOM.m.Data);
% phi    = squeeze(outData.EOM.phi.Data);
alfa  = rad2deg(squeeze(outData.EOM.AoA.Data));

Pa = squeeze(outData.Environment.Pa.Data);
a  = squeeze(outData.Environment.a.Data);
M  = squeeze(outData.Environment.M.Data);
q = squeeze(outData.Environment.q.Data);
T = squeeze(outData.Environment.T.Data);
rho = squeeze(outData.Environment.rho.Data);
g = squeeze(outData.Environment.g.Data);

drog_xsi = squeeze(outData.Parachutes.drogue.Data);
main_xsi = squeeze(outData.Parachutes.main.Data);

mdot = squeeze(outData.Staging.m_dot.Data);
Thrust = squeeze(outData.Staging.T.Data);
x_cg = squeeze(outData.Staging.x_cg.Data);
Ixx = squeeze(outData.Staging.Ixx.Data);

stageseq = squeeze(outData.Staging.flag_stage.Data);

% flight phase indeces
% Nsamples = length(timeVec);

[~, idxApo] = max(states(:,2));
[~, idxMach1] = min(abs(M-1));

ascidx = 1:idxApo;
% desidx = idxApo:Nsamples;

[maxQ, idxMaxq] = max(q(ascidx));

ascLowAtmoidx = states(ascidx,2) < settings.constant.upperAtmo; 
rentryidx = (states(:,2) < settings.constant.upperAtmo) & (states(:,5) < 0); 

timeIdxDescent = [idxApo, find(drog_xsi~=0, 1, 'first'), find(main_xsi~=0, 1, 'last')];

idxMicrog = states(:,2) > settings.constant.upperAtmo;

stage1idxs = stageseq == 1;
stage2idxs = stageseq == 2;
poweredidxs = stageseq ~= 4;
% coastingidxs = stageseq == 4;


timeVecStage1 = timeVec(stage1idxs);
timeVecStage2 = timeVec(stage2idxs);
timeVecPowered = timeVec(poweredidxs);
% timeVecUnpowered = timeVec(coastingidxs);
timeAscent = timeVec(ascidx);
% timeDescent = timeVec(desidx);
timeLowAtmo = timeAscent(ascLowAtmoidx);
timeReentry = timeVec(rentryidx);
timeKeyDes= timeVec(timeIdxDescent);
timeMicrog = timeVec(idxMicrog);
% ActualPlot
eventVecAsc = [timeVecStage1(1), timeVecStage2(1) + settings.stage2.delay/2, ...
             timeVecStage2(1) + settings.stage2.delay + settings.stage2.t(2), ...
             timeVecPowered(end)];
eventLabcAsc = {'Lifoff', 'Staging', 'Motor burnout', 'Payload separation'};

% Full trajectory ----------------------------------------------------
figure
plot(states(:,1)/1000, states(:,2)/1000, 'Linewidth', 2)
axis equal
grid on
xlabel('Downrange [km]')
ylabel('Altitude [km]')

%thrust profile ------------------------------------------------------
figure
axes
hold on; grid on; axis tight
xlabel('Time [s]'); ylabel('Thrust [kN]')

xline(eventVecAsc, '--', eventLabcAsc, 'interpreter', 'latex')
plot(timeVecPowered, Thrust(poweredidxs)/1000, 'LineWidth', 2)
ylim([0, 1.2*max(Thrust(poweredidxs)/1000)]);

% Acceleration ascent -------------------------------------------------
figure
axes
hold on; grid on; axis tight
xlabel('Time [s]'); ylabel('Total Acceleration [g]')
totAcc = vecnorm(acc(poweredidxs, [1,2]), 2, 2)/9.81;
% AccXY = a(poweredidxs, [1,2])/9.81;
xline(eventVecAsc, '--', eventLabcAsc, 'interpreter', 'latex' )
plot(timeVecPowered, totAcc, 'LineWidth', 2)
hold on; axis tight
xline(timeVecPowered(idxMach1), '--', 'Mach 1', 'interpreter', 'latex', 'HandleVisibility', 'off' );

% Atmosphere model ------------------------------------------------------
figure("WindowState", "maximized")
tiledlayout(1, 4, "TileSpacing","none")
set(gcf, "WindowState", "maximized")
altiAsc = states(ascidx,2)/1000;
T    = T(ascidx);
Pa   = Pa(ascidx);
a    = a(ascidx);
rho  = rho(ascidx);

nexttile
plot(T, altiAsc, 'r' ,'LineWidth', 2)
grid on; hold on; box on; axis tight
ylabel('Altitude [km]')
xlabel('Temperature [K]')

nexttile
yax1 = get(gca, 'YAxis');
yax1.Visible = "off";
hold on; grid on; box on; axis tight
plot(a, altiAsc, 'w--', 'LineWidth', 0.5)
plot(a(ascLowAtmoidx), altiAsc(ascLowAtmoidx), 'b', 'LineWidth', 2)
% xTick = get(gca,'XTick');
% set(gca,'XTick',xTick(2:end));
xlabel('Speed of sound [$m/s$]')

nexttile
yax1 = get(gca, 'YAxis');
yax1.Visible = "off";
hold on; grid on; box on; axis tight
xline(0)

plot(Pa/1000,  altiAsc, 'm', 'LineWidth', 2)
xTick = get(gca,'XTick');
set(gca,'XTick',xTick(2:end));
xlabel('Ambient pressure [$kPa$]')

nexttile

set(gca, "YAxisLocation", "right")
hold on; grid on; box on; axis tight
xline(0); xline(max(rho) )

plot(rho, altiAsc, 'g', 'LineWidth', 2)
xlabel('Density [$kg/m^3$]')

xTick = get(gca,'XTick');
set(gca,'XTick',xTick(2:end));
ylabel('Altitude [$km$]')

% Cd contribution plots ---------------------------------------------------
figure
plot(timeLowAtmo, CD(1:3,ascLowAtmoidx), 'Linewidth', 2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('Wave $C_{D0}$')
xline(timeVecPowered(idxMach1), '--', 'Mach 1','interpreter', 'latex', 'HandleVisibility', 'off' );
xline(eventVecAsc(2), '--', eventLabcAsc{2}, 'interpreter', 'latex','HandleVisibility','off' )
xline(eventVecAsc(3), '--', eventLabcAsc{3}, 'interpreter', 'latex', 'HandleVisibility','off' )
legend('Body', 'I Stage fins', 'II Stage fins', 'Location','southeast')

figure
plot(timeLowAtmo, CD(4:6,ascLowAtmoidx),  'Linewidth', 2)
ylim([0 2.2]); grid on; hold on;
xlabel('Time [s]'); ylabel('Skin friction $C_{D0}$')
xline(timeVecPowered(idxMach1), '--', 'Mach 1', 'interpreter', 'latex','HandleVisibility', 'off' );
xline(eventVecAsc(2), '--', eventLabcAsc{2}, 'interpreter', 'latex','HandleVisibility','off' )
xline(eventVecAsc(3), '--', eventLabcAsc{3}, 'interpreter', 'latex','HandleVisibility','off' )
legend('Body', 'II Stage fins ', 'I Stage fins', 'Location','east')

figure
plot(timeLowAtmo, CD(7,ascLowAtmoidx),  'Linewidth', 2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('Base $C_{D0}$')
xline(timeVecPowered(idxMach1), '--', 'Mach 1','interpreter', 'latex', 'HandleVisibility', 'off' );
xline(eventVecAsc(2), '--', eventLabcAsc{2}, 'interpreter', 'latex','HandleVisibility','off' )
xline(eventVecAsc(3), '--', eventLabcAsc{3},'interpreter', 'latex', 'HandleVisibility','off' )


% CN contribution plots ---------------------------------------------------
figure
plot(timeLowAtmo, CN(:,ascLowAtmoidx),  'Linewidth', 2)
grid on; hold on; axis tight; 
xlabel('Time [s]'); ylabel('$C_{N}$')
xline(timeVecPowered(idxMach1), '--', 'Mach 1','interpreter', 'latex', 'HandleVisibility', 'off' );
xline(eventVecAsc(2), '--', eventLabcAsc{2},'interpreter', 'latex', 'HandleVisibility','off' )
xline(eventVecAsc(3), '--', eventLabcAsc{3},'interpreter', 'latex', 'HandleVisibility','off' )
legend('Body', 'II stage fins', 'I stage fins', 'Location','southeast')

% Dynamics pressure ascent ------------------------------------------------
figure
plot(timeLowAtmo, q(ascLowAtmoidx)/1000,'LineWidth',2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('q [kPa]')
xline(timeAscent(idxMaxq), '--', ['Max q = ', num2str(maxQ/1000, '%3.0f'), ' kPa'], ...
    'LabelVerticalAlignment','top', 'LabelOrientation','horizontal', 'interpreter', 'latex' )

% Total drag during ascent ------------------------------------------------
figure
plot(timeLowAtmo, DragForce(ascLowAtmoidx)/1000,'LineWidth',2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('Drag [kN]')
xline(timeAscent(idxMaxq), '--', 'Max q', ...
    'LabelVerticalAlignment','top', 'LabelOrientation','aligned', ...
    'LabelHorizontalAlignment','left', 'interpreter', 'latex' )
xline(eventVecAsc(1:end-1), '--', eventLabcAsc(1:end-1),'interpreter', 'latex' )
xline(timeVecPowered(idxMach1), '--', 'Mach 1','interpreter', 'latex', 'HandleVisibility', 'off' );
ylim([0 1.2*max(DragForce(ascLowAtmoidx))/1000])
xlim([0 timeLowAtmo(end)])

% Total Lift during ascent ------------------------------------------------
figure
plot(timeLowAtmo, LiftForce(:,ascLowAtmoidx),'LineWidth',2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('Normal Force [N]')
xline(timeAscent(idxMaxq), '--', 'Max q', ...
    'LabelVerticalAlignment','top', 'LabelOrientation','aligned', ...
    'LabelHorizontalAlignment','left', 'interpreter', 'latex' )
xline(eventVecAsc, '--', eventLabcAsc, 'interpreter', 'latex' )
xline(timeVecPowered(idxMach1), '--', 'Mach 1', 'interpreter', 'latex','HandleVisibility', 'off' );
ylim([1.01*min(LiftForce(ascLowAtmoidx)) 1.2*max(LiftForce(ascLowAtmoidx))])
xlim([0 timeLowAtmo(end)])
legend('Body', 'II stage fins', 'I stage fins', 'Location','southeast')

% Static margin -----------------------------------------------------------

s_ref = settings.payload.S;

s_fin     = [settings.aeroSS.s_fin; settings.aeroFS.s_fin];               %area of the fin
AR        = [settings.aeroSS.ar_fin; settings.aeroFS.ar_fin];


CN_alfa_body = settings.aerocoef.CN_alfa_body;
beta = sqrt(abs(M(ascLowAtmoidx).^2-1));
M_Cr = sqrt(1+8./(pi*AR));

CN_alfa_fins = [(M(ascLowAtmoidx)<M_Cr(1)).*(s_fin(1)/s_ref * 4 ./ beta) + (M(ascLowAtmoidx)>=M_Cr(1)).*(s_fin(1)/s_ref * pi.*AR(1)/2),...
                (M(ascLowAtmoidx)<M_Cr(2)).*(s_fin(2)/s_ref * 4 ./ beta) + (M(ascLowAtmoidx)>=M_Cr(2)).*(s_fin(2)/s_ref * pi.*AR(2)/2)];
Ncn = size(CN_alfa_fins, 1);
CN_alfa_vec = [repmat(CN_alfa_body, [Ncn,1]), CN_alfa_fins];
CN_alfa_vec(:,3) = CN_alfa_vec(:,3) .* stage1idxs(ascLowAtmoidx);
CN_alfa_vec(:,2) = CN_alfa_vec(:,2) .* poweredidxs(ascLowAtmoidx);
CN_alfa_tot = sum(CN_alfa_vec, 2);

x_CG_vec_asc = x_cg(ascLowAtmoidx);
x_CP_vec_asc = CP_position(:,ascLowAtmoidx)';
deltaX_CG_CP = (x_CP_vec_asc - repmat(x_CG_vec_asc, [1, 3]))/(settings.overall.d_rocket);

static_margin = sum((CN_alfa_vec.*deltaX_CG_CP), 2)./CN_alfa_tot;
figure
plot(timeLowAtmo, static_margin, 'LineWidth',2)
grid on
xlabel('Time [s]'); ylabel('Static margin')
xline(eventVecAsc(1:end-1), '--', eventLabcAsc(1:end-1),'interpreter', 'latex' )
xline(timeVecPowered(idxMach1), '--', 'Mach 1', 'interpreter', 'latex','HandleVisibility', 'off' );
axis tight

% Angle of Attack ascent -------------------------------------------------
figure
plot(timeLowAtmo, alfa(ascLowAtmoidx),'LineWidth',2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('$\alpha$ [deg]')

% Parachute Acceleration speed -------------------------------------------------
figure
desAcc = vecnorm(acc(rentryidx, [1,2]), 2, 2)/9.81;

plot(timeReentry, desAcc,'LineWidth',2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('Acceleration [g]')
[~, idxspara] = findpeaks(desAcc, MinPeakHeight=5);
idxspara = idxspara(2:end);

xline(timeReentry(idxspara), '--', {'Drogue opening', 'Main opening', 'Main disreefing'}, 'LabelVerticalAlignment', 'top', 'interpreter', 'Latex')


% Parachute Descent speed -------------------------------------------------
figure
plot(timeReentry, states(rentryidx, 5),'LineWidth',2)
grid on; hold on; axis tight
xlabel('Time [s]'); ylabel('Vertical velocity [m/s]')
xline(timeReentry(idxspara), '--', {'Drogue opening', 'Main opening', 'Main disreefing'}, 'LabelVerticalAlignment', 'top', 'interpreter', 'Latex')

% Acceleration
N_steps = length(timeVec);
acc_freeF = zeros(N_steps, 2);
for ii = 1:N_steps
    
gamma = states(ii,3);

R_fixed2body = [cos(gamma), -sin(gamma);
                sin(gamma),  cos(gamma)];
acc_body = R_fixed2body * (((acc(ii, [1,2]) + [0, g(ii)])/9.81)');

acc_freeF(ii,:) = abs(acc_body');

end

figure
semilogy(timeMicrog, acc_freeF(idxMicrog, :),  'Linewidth', 2)
xlabel('Time [s]'); ylabel('$\mu$g quality [g]')
legend('Axial acceleration', 'Lateral acceleration', 'location', 'northwest')
grid on; hold on; axis tight
yline(1e-5, '--', 'Axial requirement','interpreter', 'latex', 'HandleVisibility', 'off' );
yline(1e-6, '--', 'Lateral requirement','interpreter', 'latex', 'HandleVisibility','off' )


%Mach over time
figure;
plot(timeVecPowered,M(1:length(timeVecPowered)), 'lineWidth', 2);
xlabel('Time [s]')
ylabel('M')
grid on; axis tight
xline(eventVecAsc, '--', eventLabcAsc, 'interpreter', 'latex')

%Altitude over time
figure;
plot(timeVec(ascLowAtmoidx),states(ascLowAtmoidx,2)/1000, 'lineWidth', 2);
xlabel('Time [s]')
ylabel('Altitude [km]')
grid on; axis tight

% Rocket plot
eng1    = load("data/Eng1.mat");
eng2    = load("data/Eng2.mat");
strM    = load("data/STRmass.mat");
strdim  = load("data/STRsize.mat");
pld     = load("data/Payload.mat");
win1    = load("data/aero1stage.mat");
win2    = load("data/aero2stage.mat");
Mpay = 50;
R0 =170;
%% Preprocessing
Mrod1  = eng1.Lg * pi * eng1.Ri^2 * eng1.rhoProp;
Mtube1 = eng1.Lg * pi * (R0^2 - eng1.Ro^2) * eng1.rhoProp;

Mrod2  = eng2.Lg * pi * eng2.Ri^2 * eng2.rhoProp;
Mtube2 = eng2.Lg * pi * (R0^2 - eng2.Ro^2) * eng2.rhoProp;

% Rocket Radii

R1 = R0 + strdim.thermThick;
R2 = R1 + strdim.thickStr;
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

N = 0;
idxsg1 = []; % first tube and rod indeces
idxw1  = [9, 16]; % wings indeces
figure

[~, ~, ~] = rigidModel(eng1.Ri, massVec, RoVec, RiVec, LVec, x0Vec, ...
                                 x_cgvec, IVec, idxsg1, idxw1, N, eng1.rhoProp, ...
                                 pld.ogiveFun, eng1.funNoz, eng2.funNoz, win1.pol, win2.pol);

hold on; axis tight; 
xCG = x_cg(ascLowAtmoidx);
plot(xCG*1000, timeLowAtmo*100, 'g')
xCp = static_margin*(settings.overall.d_rocket) + xCG;
plot(xCp*1000, timeLowAtmo*100, 'r')
% ax = get(gca);
set(gca,'yticklabels',{'0', '20', '40', '60'})
set(gca, 'yaxislocation', 'right')
xlabel('Distance from nose [mm]'); ylabel('Time [s]')
legend('','','','','','','','','','','','','','','','','','','','','','','','CG','CP', 'Location','southeast');
camroll(270)

end