% Sensitivity of the apogee to stage parameters (analytical burnout and
% coasting relations), used for the Pareto ranking of design parameters.
% Symbolic Math Toolbox required.

%% Sensitivity Analysis
clearvars; clc; close all;

% set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
% set(groot, 'defaulttextinterpreter', 'latex');
% set(groot, 'defaultLegendInterpreter', 'latex');
% set(groot, 'defaultLegendInterpreter', 'latex');
% set(groot, 'defaultLineLineWidth', 1);
% set(0, 'defaultConstantLineFontSize', 16);
% set(0, 'defaultFigureColor', [38, 37, 36]/255)
% set(0, 'DefaultAxesXColor', 'w')
% set(0, 'DefaultAxesYColor', 'w')
% set(0, 'defaultConstantLineColor', 'w')
% set(0, 'defaultLegendTextColor', 'w')
% set(0, 'defaultLegendColor', [38, 37, 36]/255)
% set(0, 'defaultAxesGridColor', 'w')

% The equation considered is the one concerning the altitude to reach, as
% it is one of the more important constraints.

g_0 = 9.81 ;                    %[m/s^2]

% Data from baseline and multistage optimization

Isp = [240.95, 241.67] ;        %[s]

c = Isp*g_0 ;                   %[m/s]

t_b = [42.05, 57.25] ;          %[s]

Mtot = 437.55 ;
Mprop1 = 209.49 ;
Mstage1 = 261.86 ;
Mprop2 = 84.55 ;

MR = [(Mtot-Mprop1)/(Mtot), (Mtot-Mstage1-Mprop2)/(Mtot-Mstage1)] ; %[-]

M_0 = [Mtot, Mtot-Mstage1] ;              %[kg]

mdot_p = [Mprop1/t_b(1), Mprop2/t_b(2)] ; %[kg/s]

% Check on propellant mass flow rate
T = [1.1775e4, 3.5014e3] ;
mdot_pc = T./(Isp*g_0) ;

% Height equation to maximize. The code is pretty much the same as the
% Firing Strategy one.

vbo = zeros(1, 2) ;
hbo = zeros(1, 2) ;

vbo(1) = - c(1) * log(MR(1)) - g_0 * t_b(1) ;
hbo(1) = c(1) * M_0(1) / mdot_p(1) * (MR(1) * log(MR(1)) - MR(1) + 1 ) - 0.5 * g_0 * t_b(1)^2 ;

vbo(2) = vbo(1) - c(2) * log(MR(2)) - g_0 * t_b(2) ;
hbo(2) = vbo(1) * t_b(2) + c(2) * M_0(2) / mdot_p(2) * (MR(2) * log(MR(2)) - MR(2) + 1 ) - 0.5 * g_0 * t_b(2)^2 ;

hbo_tot = hbo(1) + hbo(2) ;            % Total Firing Firing height

h_c = vbo(2)^2 / (2 * g_0) ;           % Height reached after coasting phase.

h_tot = hbo_tot + h_c ; 

%% Derivatives

g_0 = 9.81 ;

syms tb1 tb2 Isp1 Isp2 m01 m02 mp1 mp2 ms1

% Vector containing the symbolic variables to ease further substitution
symbols = [tb1, tb2, Isp1, Isp2, m01, m02, mp1, mp2, ms1] ;

% Vector containing the parameters of our rocket
parameters = [42.05, 57.25, 240.95, 241.67, 437.55, 175.69, 209.49, 84.55, 52.37] ;

% Height function
h = Isp1 * g_0 * m01 / (mp1/tb1) * ( (m01-mp1)/m01 * log((m01-mp1)/m01) - (m01-mp1)/m01 + 1 ) - 0.5 * g_0 * tb1^2 + ...         % hbo1
    (- Isp1 * g_0 * log((m01-mp1)/m01) - g_0 * tb1) * tb2 + ...                                                                 % vb01
    Isp2 * g_0 * m02 / (mp2/tb2) * ( (m01-mp1-ms1-mp2)/(m01-mp1-ms1) * log((m01-mp1-ms1-mp2)/(m01-mp1-ms1)) - ...             % hb02
    (m01-mp1-ms1-mp2)/(m01-mp1-ms1) + 1 ) - 0.5 * g_0 * tb2^2 + ...                                                             % hb02
    ((- Isp1 * g_0 * log((m01-mp1)/m01) - g_0 * tb1) + (- Isp2 * g_0 * log((m01-mp1-ms1-mp2)/(m01-mp1-ms1)) - g_0 * tb2))^2 / ... % hc
    (2*g_0) ;

% Check to verify the validity of the above formula
h_val = double(subs(h, symbols, parameters)) ;

% Derivatives
dhdtb1 = diff(h, tb1) ;
dhdtb2 = diff(h, tb2) ;
dhdIsp1 = diff(h, Isp1) ;
dhdIsp2 = diff(h, Isp2) ;
dhdm01 = diff(h, m01) ;
dhdm02 = diff(h, m02) ;
dhdmp1 = diff(h, mp1) ;
dhdmp2 = diff(h, mp2) ;
dhdms1 = diff(h, ms1) ;

% Derivatives evaluation
dhdtb1_val = subs(dhdtb1, symbols, parameters) ;
dhdtb2_val = subs(dhdtb2, symbols, parameters) ;
dhdIsp1_val = subs(dhdIsp1, symbols, parameters) ;
dhdIsp2_val = subs(dhdIsp2, symbols, parameters) ;
dhdm01_val = subs(dhdm01, symbols, parameters) ;
dhdm02_val = subs(dhdm02, symbols, parameters) ;
dhdmp1_val = subs(dhdmp1, symbols, parameters) ;
dhdmp2_val = subs(dhdmp2, symbols, parameters) ;
dhdms1_val = subs(dhdms1, symbols, parameters) ;

% Vector containing all the derivatives evaluations
dh = double([dhdtb1_val, dhdtb2_val, dhdIsp1_val, dhdIsp2_val, dhdm01_val, ... 
             dhdm02_val, dhdmp1_val, dhdmp2_val, dhdms1_val]) ;

% Adimensionalization
dh_adim = dh.*(parameters/h_val) ;

% Total Sensitivity
sensitivity_tot = sum(abs(dh_adim)) ;

% Weight percentage
perc = dh_adim/sensitivity_tot * 100 ;

% Vectors with percentage ordered in descending magnitude
[weights, idx] = sort(perc, 'descend', 'ComparisonMethod','abs') ;

% Cycle to find the most influencing values
par = 0 ;
i = 0 ;

while par <= 80
    i = i + 1 ;
    par = par + abs(weights(i)) ;
end

fprintf('The first %1.0f values are the ones to consider. These are:\n', i)

for j = 1 : i
    fprintf('%s = %1.2f %%\n', symbols(idx(j)), weights(j))
end

fprintf('Total = %1.2f %%\n', par)

labels = ["$M_0\ 1^{st}$ stage" "$m_p\ 1^{st}$ stage" "$m_p\ 2^{nd}$ stage" ...
          "$I_{sp}\ 1^{st}$ stage" "$I_{sp}\ 2^{nd}$ stage" ...
          "$m_s\ 1^{st}$ stage" "$t_b\ 1^{st}$ stage" "$t_b\ 2^{nd}$ stage" ...
          "$M_0\ 2^{nd}$ stage"] ;

abs_weights = round(abs(weights)) ;
pareto(abs_weights, labels) ;
yline(80, '--', 'LineWidth', 1)
grid on












