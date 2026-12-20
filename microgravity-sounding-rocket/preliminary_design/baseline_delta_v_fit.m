% Baseline: Delta-V required for 200 km with a 50 kg payload, from a
% quadratic surface fitted to historical sounding rockets.
% Curve Fitting Toolbox required.

%% Delta V interpolation w/ Payload
clc; clear; close all;

set(0, 'defaultTextInterpreter', 'tex')
set(0, 'defaultAxesTickLabelInterpreter', 'latex')
set(0, 'defaultFigureColormap', turbo(256)) ;
% set(0, 'defaultAxesXMinorGrid', 'on') ;
% set(0, 'defaultAxesYMinorGrid', 'on') ;
set(0, 'defaultAxesFontName', 'Palatino Linotype', 'defaultTextFontName', 'Palatino Linotype') ;
set(0, 'defaultSurfaceEdgeAlpha', 0.3) ;
set(0, 'defaultLineLineWidth', 0.1) ;
set(0, 'defaultFigureColor', [1; 1; 1]) ;
set(0, 'defaultAxesColor', 'none') ;
set(0,'DefaultAxesFontSize', 16) ;
set(0, 'defaultLegendInterpreter', 'latex') ;
set(0, 'defaultConstantLineFontSize', 16);
set(0, 'defaultFigureColor', [38, 37, 36]/255)
set(0, 'DefaultAxesXColor', 'w')
set(0, 'DefaultAxesYColor', 'w')
set(0, 'DefaultAxesZColor', 'w')
set(0, 'defaultConstantLineColor', 'w')
set(0, 'defaultLegendTextColor', 'w')
set(0, 'defaultLegendColor', [38, 37, 36]/255)
set(0, 'defaultAxesGridColor', 'w')

% Data--[skylark6, nike-apache, nike-cajun, nike-orion, kappa9m, kappa8, iris]

Delta_V = [2360.319; 2555.426; 2872.768; 1962.52; 3276.175; 3289.047; 2447.493];     %kg
H = [380 200 120 140 350 160 320]';                                                  %m 
M_PL = [100 36 23 68 50 50 45]';                                                     %kg
H_Space = linspace(0, 1.2*max(M_PL), 1000);

Pot_energy = H .* M_PL; %[J]

% Interp Delta V vs Altitude

[Vq2] = fit([H, M_PL], Delta_V, 'poly22');
figure
p = plot(Vq2, [H, M_PL], Delta_V);
p = p(2);
p.MarkerSize = 10;
hold on
scatter3(200,50,3.096189064092989e+03,50,'w','MarkerFaceColor','g')
zlim([0 5000])
xlabel('H [km]'); ylabel('M_{PL} [kg]'); zlabel('\Delta V [m/s]');
Delta_V_Ext2 = Vq2(200, 50); 
legend('Interpolated data', 'Selected Value')

% figure
% Vq3 = fit(H, Delta_V, 'poly3');
% plot(Vq3, H, Delta_V, 'predfunc')
% hold on; grid on
% obj_50kg_200km = 50 * 200 ;
% plot(obj_50kg_200km, Vq3(obj_50kg_200km), 'ko', 'MarkerFaceColor', 'k')
% text(obj_50kg_200km*1.2, Vq3(obj_50kg_200km)*1.2, 'Energy @ 50 kg , 200 km')
% text(obj_50kg_200km*1.2, Vq3(obj_50kg_200km)*1.3, ['Predicted Launch Mass = ', num2str(Vq3(obj_50kg_200km), '%4.0f'), 'kg'])
% legend off
% ylabel('M_{Gross}'); xlabel('Energy');