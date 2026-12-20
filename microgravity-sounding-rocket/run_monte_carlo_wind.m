%% muExpress sounding rocket: landing dispersion due to wind
% Launch Systems, Politecnico di Milano, A.Y. 2022-23 (team project)
%
% Starting from the nominal trajectory, the capsule drift under the
% parachutes is evaluated for 1,500 wind cases: 100 random intensities
% between 1 and 15 m/s, each with 15 random directions.

clearvars; close all; clc; format long;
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
set(0,'DefaultAxesFontSize', 16) ;
set(0, 'defaultLegendInterpreter', 'latex') ;
set(0, 'defaultLegendInterpreter', 'latex');
set(0, 'defaultConstantLineFontSize', 16);
set(0, 'defaultFigureColor', [38, 37, 36]/255)
set(0, 'DefaultAxesXColor', 'w')
set(0, 'DefaultAxesYColor', 'w')
set(0, 'defaultConstantLineColor', 'w')
set(0, 'defaultLegendTextColor', 'w')
set(0, 'defaultLegendColor', [38, 37, 36]/255)
set(0, 'defaultAxesGridColor', 'w')


tic
run_nominal_flight;                % sets paths, settings and the nominal case
out = sim('trajectory_sim.slx') ;
toc
close all

%% MC w/o launchrail heading
g_0 = 9.81 ;
N = 15 ; % Population number

%Set of different wind magnitude values
%AvgWindMag = linspace (1, 20, 50) ;
  AvgWindMag = 1 + (15-1) * rand(1,100) ;
%Output of nominal simulation
x = out.EOM.States.Data(end, 1) ;

%Time of capsule descent 
t_open_main = find(out.Parachutes.main.Data <= 0) ;
t_open_main = t_open_main(end) + 1 ;
t_land = find(out.EOM.States.Data(5 : end, 2) <= 0) ;
t_land = t_land(end) ;
% t_descent = out.tout(t_land) - out.tout(t_open_main) ;
t_descent = out.tout(t_land) - 150 ;



M = length(AvgWindMag) * N;
x_wind = zeros (M, 1) ;
y_wind = zeros (M, 1) ;
int = zeros(M, 1);
tic
k = 0;
for i = 1 : length(AvgWindMag)
    for w = 1 : N
        k = k + 1;
        
        WindMag = AvgWindMag (i) ; 
        angle = 2 * pi * rand ;
        x_wind(k) = x + WindMag * t_descent * cos(angle) ; 
        y_wind(k) = WindMag * t_descent * sin(angle) ;
        
        int(k) = WindMag;
    end
end           
toc

% Post-processing

% Data rearranging
x_w = x_wind;
y_w = y_wind;
norm_xy = vecnorm([x_w, y_w], 2, 2);
[sort_x_y, idxs] = sort(norm_xy);
x_sorted = x_w(idxs)./1000;
y_sorted = y_w(idxs)./1000;

% Average and standard deviation
avg_x = mean(x_sorted) ;
avg_y = mean(y_sorted) ;

sig_x = std(x_sorted, 0) ;
sig_y = std(y_sorted, 0) ;
int = int(idxs);

% Plot
figure()
axes
hold on
scatter(x_sorted , y_sorted, 8, int, 'filled', 'DisplayName', 'Payload landing points')
colormap(gca, 'jet')
xlabel('Downrange [km]') ; ylabel('Crossrange [km]')
c = colorbar ;
c.Label.Interpreter = "latex" ;
c.Label.String = 'Wind intensity [m/s]' ;
plot(x/1000, 0, 'pr', 'MarkerSize', 20, 'MarkerFaceColor', 'y', 'DisplayName', 'Nominal landing point')
ellipse(sig_x, sig_y, 0, avg_x, avg_y, 'w', 100, '$\sigma_{CEP}$', '-')
ellipse(2*sig_x, 2*sig_y, 0, avg_x, avg_y, 'w', 100, '$2\sigma_{CEP}$', '-.')

grid on
axis tight
%axis equal
% ylim([-6.5 6.5]) ; xlim([55 75]) ; 
legend('Interpreter','latex')
% legend('Landing points', 'Nominal landing point', '$1\sigma$', '$2\sigma$')