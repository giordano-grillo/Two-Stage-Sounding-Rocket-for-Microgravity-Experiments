%% muExpress sounding rocket: plots of the Monte Carlo dispersion results
% Loads data/MCpoints.mat (saved by run_monte_carlo_dispersion.m) and plots
% the landing points of capsule and stages and the apogee distribution.

clc; close all; clear;
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'src', 'third_party'));

set(0, 'defaultTextInterpreter', 'tex')
set(0, 'defaultAxesTickLabelInterpreter', 'tex')
set(0, 'defaultFigureColormap', turbo(256)) ;
% set(0, 'defaultAxesXMinorGrid', 'on') ;
% set(0, 'defaultAxesYMinorGrid', 'on') ;
set(0, 'defaultAxesFontName', 'Palatino Linotype', 'defaultTextFontName', 'Palatino Linotype') ;
set(0, 'defaultSurfaceEdgeAlpha', 0.3) ;
set(0, 'defaultLineLineWidth', 2) ;
set(0, 'defaultFigureColor', [1; 1; 1]) ;
set(0, 'defaultAxesColor', 'none') ;
set(0, 'DefaultAxesFontSize', 16) ;
set(0, 'defaultLegendInterpreter', 'latex') ;
set(0, 'DefaultAxesFontSize',16);
set(0, 'defaultLegendInterpreter', 'latex');
set(0, 'defaultConstantLineFontSize', 16);
set(0, 'defaultFigureColor', [38, 37, 36]/255)
set(0, 'DefaultAxesXColor', 'w')
set(0, 'DefaultAxesYColor', 'w')
set(0, 'defaultConstantLineColor', 'w')
set(0, 'defaultLegendTextColor', 'w')
set(0, 'defaultLegendColor', [38, 37, 36]/255)
set(0, 'defaultAxesGridColor', 'w')

load(fullfile(root, "data", "MCpoints.mat"))
z_apo = z_apo/1000 ;
sig_x = std(x_pos) ;
sig_y = std(y_pos) ;

avg_x = mean(x_pos) ;
avg_y = mean(y_pos) ;
 
% x = linspace(-150000, 150000, 10000) ;
% y = sqrt(150000^2 - x.^2) ;
% plot(x, y, 'b', x, - y, 'b', 'LineWidth', 2)
% hold on
xstage1_resh = vecnorm([xstage1_resh, ystage1_resh], 2, 2) ;
xstage1_resh = vecnorm([xstage1_resh, ystage1_resh], 2, 2) ;

ang = atan2(y_pos, x_pos) ;
xstage1_resh = xstage1_resh .* cos(ang) ;
ystage1_resh = xstage1_resh .* sin(ang) ;

xstage2_resh = xstage2_resh .* cos(ang) ;
ystage2_resh = xstage2_resh .* sin(ang) ;


% Capsule
figure()
axes
hold on

xlabel('Downrange [km]')
ylabel('Crossrange [km]')
grid on
axis tight
axis equal
                
m_max = max(y_pos./x_pos) ;
m_min = min(y_pos./x_pos) ;
fplot(@(x) m_max*x, [0 100], '-.', 'HandleVisibility', 'off', 'LineWidth', 1, 'Color', [0.5 0.5 0.5])
fplot(@(x) m_min*x, [0 100], '-.', 'HandleVisibility', 'off', 'LineWidth', 1, 'Color', [0.5 0.5 0.5])

plot(0, 0, 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'k', 'DisplayName','Launch site')

scatter(xstage1_resh/1000, ystage1_resh/1000, 1, 'g', 'filled', 'DisplayName', 'Stage 1 landing points')
scatter(xstage2_resh/1000, ystage2_resh/1000, 1, 'b', 'filled', 'DisplayName', 'Stage 2 landing points')
xlabel('Downrange [km]')
ylabel('Crossrange [km]')
scatter(x_pos/1000, y_pos/1000, 1, 'r', 'filled', 'DisplayName', 'Payload landing points')

ellipse(sig_x/1000, sig_y/1000, 0, avg_x/1000, avg_y/1000, 'w', 100, '$\sigma_{CEP}$', '-')
ellipse(2*sig_x/1000, 2*sig_y/1000, 0, avg_x/1000, avg_y/1000, 'w', 100, '$2\sigma_{CEP}$', '--')

% ellipse(3*sig_x/1000, 3*sig_y/1000, 0, avg_x/1000, avg_y/1000, 'k')
plot(avg_x/1000, avg_y/1000, 'pr', 'MarkerSize',20, 'MarkerFaceColor', 'y', 'DisplayName', 'Average landing point')
legend('Interpreter','latex')
figure
z_apo_ok = z_apo(z_apo >= 200) ;
z_apo_nook = z_apo(z_apo < 200) ;

histogram(z_apo_ok)
hold on
grid on
histogram(z_apo_nook)

xlabel('Apogee [km]')
ylabel('N°')
% sig = std(z_apo);
% xline(sig+ mean(z_apo)) ;
% xline(-sig++ mean(z_apo));
% xline(2*sig+ mean(z_apo)) ;
% xline(-2*sig++ mean(z_apo));

% npoints = 16807; % N punti
% NN = repmat((1:npoints)', 1);
% xAVG = cumsum(x_pos)./NN;
% xSIG = sqrt((cumsum(x_pos.^2) ./NN) - (cumsum(x_pos)./ NN).^2);
% 
% 
% figure()
% plot(NN, xSIG)

% Standard deviation and mean

samples = linspace(1, 7^5, 7^5) ;

figure(3)
subplot(2, 1, 1)
plot(samples, sigma_xpos/1000)
grid on
xlabel('Samples')
ylabel('\sigma_x [km]')
ylim([0 15])

subplot(2, 1, 2)
plot(samples, x_mean/1000)
grid on
xlabel('Samples')
ylabel('Mean [km]')
ylim([54 70])











