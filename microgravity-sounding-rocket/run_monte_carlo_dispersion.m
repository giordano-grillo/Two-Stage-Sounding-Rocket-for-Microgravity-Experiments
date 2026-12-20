%% muExpress sounding rocket: Monte Carlo dispersion analysis
% Launch Systems, Politecnico di Milano, A.Y. 2022-23 (team project)
%
% The five most influential parameters from the sensitivity (Pareto)
% analysis are sampled with a Latin hypercube, 7 levels each, and every
% combination is simulated (7^5 = 16,807 flights):
%   - launch mass                         +/- 1%
%   - first-stage burn time (prop. mass)  +/- 2%
%   - second-stage burn time (prop. mass) +/- 2%
%   - first-stage specific impulse        +/- 3%
%   - launch rail elevation               +/- 0.5 deg
% A 15 m/s wind with random direction (the launch limit) displaces the
% capsule during the parachute descent and the spent stages during their
% ballistic fall. Results are saved to data/MCpoints.mat.
%
% Runtime: many hours (16,807 Simulink runs).

clearvars; close all; clc; format long;
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaulttextinterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultLineLineWidth', 1);

run_nominal_flight                 % sets paths, settings and the nominal case
tic
out = sim('trajectory_sim.slx') ;
toc
close all

% Maximum wind speed to be able to launch, otherwise launch is rescheduled
AvgWindMag = 15 ;

%% MC w/o launchrail heading
g_0 = 9.81 ;
N = 7 ; % Population number

% Launch mass: -40.33% influence
Mass_launch = settings.overall.launchMass ;
ML_varpos = Mass_launch*1.01 ;
ML_varneg = Mass_launch*0.99 ;

% Propellant mass first stage: 25.81% influence
% We consider burning times instead, there's a direct correlation between
% them but mp does not influence tburn in the simulation
tb1 = settings.stage1.tburn ;
tb1_varpos = tb1*1.02 ;
tb1_varneg = tb1*0.98 ;

% Propellant mass second stage: 10.40% influence
tb2 = settings.stage2.tburn ;
tb2_varpos = tb2*1.02 ;
tb2_varneg = tb2*0.98 ;

% Specific impulse first stage: 8.91% influence
Isp = settings.stage1.ve/g_0 ;
Isp_varpos = Isp*1.03 ;
Isp_varneg = Isp*0.97 ;

% Launch rail angle
lr_ang = settings.launchrail.angle ;
lrang_varpos = lr_ang + deg2rad(0.5) ;
lrang_varneg = lr_ang - deg2rad(0.5) ;

% Latin Hypercube build-up
ML_rnd  = lhsdesign_modified(N, ML_varneg, ML_varpos) ;
tb1_rnd = lhsdesign_modified(N, tb1_varneg, tb1_varpos) ;
tb2_rnd = lhsdesign_modified(N, tb2_varneg, tb2_varpos) ;
Isp_rnd = lhsdesign_modified(N, Isp_varneg, Isp_varpos) ;
lr_rnd  = lhsdesign_modified(N, lrang_varneg, lrang_varpos) ;

% rnd_var = [ML_rnd, tb1_rnd, tb2_rnd, Isp_rnd, lr_rnd] ;

% Capsule state
x_pos = zeros(N, N, N, N, N) ;
x_resh = zeros(N^5, 1) ;
x_mean = zeros(N^5, 1) ;
sigma_xpos = zeros(N^5, 1) ;

y_pos = zeros(N, N, N, N, N) ;
y_resh = zeros(N^5, 1) ;
y_mean = zeros(N^5, 1) ;
sigma_ypos = zeros(N^5, 1) ;

z_pos = zeros(N, N, N, N, N) ;
z_resh = zeros(N^5, 1) ;
z_mean = zeros(N^5, 1) ;
sigma_zpos = zeros(N^5, 1) ;
z_apo = zeros(N, N, N, N, N) ;

% Stage 1 state
xstage1_pos = zeros(N, N, N, N, N) ;
ystage1_pos = zeros(N, N, N, N, N) ;
xstage1_resh = zeros(N^5, 1) ;
ystage1_resh = zeros(N^5, 1) ;

% Stage 2 state
xstage2_pos = zeros(N, N, N, N, N) ;
ystage2_pos = zeros(N, N, N, N, N) ;
xstage2_resh = zeros(N^5, 1) ;
ystage2_resh = zeros(N^5, 1) ;

% vx    = zeros(N, N, N, N, N) ;
% vz    = zeros(N, N, N, N, N) ;

id = 1 ;

% figure()
% axes
% hold on
% grid minor
tic
for i = 1 : N
    for j = 1 : N
        for k = 1 : N 
            for l = 1 : N
                for m = 1 : N
                    MLsel  = ML_rnd(i)  ;
                    tb1sel = tb1_rnd(j) ;
                    tb2sel = tb2_rnd(k) ;
                    Ispsel = Isp_rnd(l) ;
                    lrsel  = lr_rnd(m)  ;
                    settings.overall.launchMass = MLsel ;
                    settings.stage1.tburn = tb1sel ;
                    settings.stage2.tburn = tb2sel ;
                    settings.stage1.ve = Ispsel*g_0 ;
                    settings.launchrail.angle = lrsel ;
                    % States: x, y, gamma, vx, vy, gammadot, m
%                     settings.main.S = 0 ;
%                     settings.drogue.S = 0 ;
%                     settings.payload.Cd = 0 ;
                    settings.constant.y0 = [0; 0; lrsel; 0; 0; 0; MLsel];
                    out = sim('trajectory_sim.slx') ;
                    %plot(out.EOM.States.Data(:, 1), out.EOM.States.Data(:, 2))
                    %drawnow
                    ang = 2*pi*rand;

                    t_open_main = find(out.Parachutes.main.Data <= 0) ;
                    t_open_main = t_open_main(end) ;
                    t_descent = out.tout(end) - out.tout(t_open_main) ;
                    % Capsule State
                    x_pos(i, j, k, l, m) = out.EOM.States.Data(end, 1)+ AvgWindMag * t_descent * cos(ang) ;
                    z_pos(i, j, k, l, m) = out.EOM.States.Data(end, 2) ;
                    z_apo(i, j, k, l, m) = max(out.EOM.States.Data(:, 2)) ;

%                    vx(i, j, k, l, m) = out.EOM.States.Data(t_open_main, 4) ;
%                    vz(i, j, k, l, m) = out.EOM.States.Data(t_open_main, 5) ;
                    y_pos(i, j, k, l, m) = AvgWindMag * t_descent * sin(ang);
                    x_resh(id) = x_pos(i, j, k, l, m) ;
                    x_mean(id) = mean(x_resh(1 : id)) ;
                    sigma_xpos(id) = std(x_resh(1 : id)) ;
                    y_resh(id) = y_pos(i, j, k, l, m) ;
                    y_mean(id) = mean(y_resh(1 : id)) ;
                    sigma_ypos(id) = std(y_resh(1 : id)) ;
                    z_resh(id) = z_pos(i, j, k, l, m) ;
                    z_mean(id) = mean(z_resh(1 : id)) ;
                    sigma_zpos(id) = std(z_resh(1 : id)) ;

                    % Stage 1
                    tburn1_idx = find(out.tout <= tb1sel) ;
                    tburn1_idx = tburn1_idx(end) ;
                    xstage1_0 = out.EOM.States.Data(tburn1_idx, 1) ;
                    zstage1_0 = out.EOM.States.Data(tburn1_idx, 2) ;
                    vxstage1_0 = out.EOM.States.Data(tburn1_idx, 4) * (tb2/tb2sel) ;
                    vzstage1_0 = out.EOM.States.Data(tburn1_idx, 5) * (tb2/tb2sel) ;
                    % Parabolic motion of the first stage
                    tstage1_land = (vzstage1_0 + sqrt(vzstage1_0^2 + 2*zstage1_0*g_0))/g_0 ;
                    xstage1_pos(i, j, k, l, m) = xstage1_0 + vxstage1_0 * tstage1_land ;
                    ystage1_pos(i, j, k, l, m) = AvgWindMag * tstage1_land ;
                    xstage1_resh(id) = xstage1_pos(i, j, k, l, m) ;
                    ystage1_resh(id) = ystage1_pos(i, j, k, l, m) ;

                    % Stage 2
                    tburn2_idx = find(out.tout <= tb2sel + tb1sel + settings.stage2.delay + settings.payload.sepDelay) ;
                    tburn2_idx = tburn2_idx(end) ;
                    xstage2_0 = out.EOM.States.Data(tburn2_idx, 1) ;
                    zstage2_0 = out.EOM.States.Data(tburn2_idx, 2) ;
                    vxstage2_0 = out.EOM.States.Data(tburn2_idx, 4) ;
                    vzstage2_0 = out.EOM.States.Data(tburn2_idx, 5) ;
                    % Parabolic motion of the second stage
                    tstage2_land = (vzstage2_0 + sqrt(vzstage2_0^2 + 2*zstage2_0*g_0))/g_0 ;
                    % tstage2_land = out.tout(end) - t_descent ;
                    xstage2_pos(i, j, k, l, m) = xstage2_0 + vxstage2_0 .* tstage2_land ;
                    ystage2_pos(i, j, k, l, m) = AvgWindMag * tstage2_land ;
                    xstage2_resh(id) = xstage2_pos(i, j, k, l, m) ;
                    ystage2_resh(id) = ystage2_pos(i, j, k, l, m) ;

                    id = id + 1 ;
                end
            end
        end
    end
end
toc

samples = linspace(1, N^5, N^5) ;

%% Plots

% Standard deviation and mean
figure(1)
subplot(2, 1, 1)
plot(samples, sigma_xpos/1000)
grid minor
xlabel('Samples')
ylabel('$\sigma_x$ [km]')
ylim([0 15])

subplot(2, 1, 2)
plot(samples, x_mean/1000)
grid minor
xlabel('Samples')
ylabel('Mean [km]')
ylim([54 80])

x_pos = reshape(x_pos, N^5, 1) ;
y_pos = reshape(y_pos, N^5, 1) ;
z_pos = reshape(z_pos, N^5, 1) ;
% vx = reshape(vx, N^5, 1) ;
% vz = reshape(vz, N^5, 1) ;

z_apo = reshape(z_apo, N^5, 1) ;

sig_x = std(x_pos) ;
sig_y = std(y_pos) ;

avg_x = mean(x_pos) ;
avg_y = mean(y_pos) ;
 
% x = linspace(-150000, 150000, 10000) ;
% y = sqrt(150000^2 - x.^2) ;
% plot(x, y, 'b', x, - y, 'b', 'LineWidth', 2)
% hold on

% Capsule
figure(2)
colormap('Jet')
scatter(x_pos/1000, y_pos/1000, 7, z_apo/1000, 'filled')
hold on
plot(avg_x/1000, avg_y/1000)
ellipse(sigma_xpos(end)/1000, sigma_ypos(end)/1000, 0, avg_x/1000, avg_y/1000, 'r', 1000, '', '-')
ellipse(2*sigma_xpos(end)/1000, 2*sigma_ypos(end)/1000, 0, avg_x/1000, avg_y/1000, 'b', 1000, '', '-')
ellipse(3*sigma_xpos(end)/1000, 3*sigma_ypos(end)/1000, 0, avg_x/1000, avg_y/1000, 'k', 1000, '', '-')
xlabel('x [km]')
ylabel('y [km]')
title('Capsule')
grid minor
axis tight
colorbar

% First Stage
figure(3)
colormap('Jet')
scatter(xstage1_resh/1000, ystage1_resh/1000, 7, z_apo/1000, 'filled')
xlabel('x [km]')
ylabel('y [km]')
title('Stage 1')
grid minor
axis tight
colorbar

figure(4)
colormap('Jet')
scatter(xstage2_resh/1000, ystage2_resh/1000, 7, z_apo/1000, 'filled')
xlabel('x [km]')
ylabel('y [km]')
title('Stage 2')
grid minor
axis tight
colorbar

z_apo = reshape(z_apo, N^5, 1) ;
z_aporeach = find(z_apo >= 200000) ;
aporeach = length(z_aporeach) / length(z_pos) * 100 ; 

save(fullfile("data", "MCpoints"), "xstage2_resh", "xstage1_resh", "x_pos", "ystage2_resh", "ystage1_resh", "y_pos", "z_apo", "sigma_xpos", "x_mean")



