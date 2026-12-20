% Drag (wave, skin friction, base) versus Mach and normal-force
% coefficient versus angle of attack for the full vehicle.
% Standalone script with its own inputs.

%% AERODYNAMICS PARAMETERS ESTIMATION %%%%%%
close all
clear
clc

set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaulttextinterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultLineLineWidth', 1);


%% initialize vectors to save data

Mach_Vec = linspace(0.1,10,100);
Cd_rocket_vec = zeros(length(Mach_Vec),1);
Cd_wave_vec = zeros(length(Mach_Vec),1);
Cd_friction_vec = zeros(length(Mach_Vec),1);
Cd_base_vec = zeros(length(Mach_Vec),1);

alfa_vec = linspace(0, pi/2, 90);
Cn_rocket_vec = zeros(length(alfa_vec),1);
Cn_body_Vec = zeros(length(alfa_vec),1);
Cn_wings_Vec = zeros(length(alfa_vec),1);
%% DATA INPUT
H = 100e3; % m % reference geopotential altitude 
l_nose = 80e-2; % m
k_int = 1.25; %interaction factor
d = 268e-3; % m
fineness_ratio_rocket = 15;
l_rocket = fineness_ratio_rocket*d; % m
fineness_ratio = l_nose/d;
bluntness = 0.1*l_nose;
A_nose= bluntness*pi*d^2/4; 
S_Ref = pi*d^2/4; % cross section area of the rocket
A_ref = S_Ref;
S = l_rocket*pi*d; %planform area of the rocket
CDN = 0.52;
N_fins = 4;

M_per = 1.8; % !!!!!
alfa_wings = 0; % i consider fins parallel to the rocket axis
delta = pi/3; % angle of the leading edge of fin section
Lambda = 0; % angle of the leading edge sweep angle of a fin
b = 30e-2;

Ct = 15e-2;
Cm = 45e-2;
Cm_ac = (Ct+Cm)/2; % m %mean aerodynamic chord
S_fins = b/2*(Cm+Ct)/2; % m^2 %suppose trapezoid
t_m_ac = 1e-2; % m, thickness of a fin

eta = 1; 
AR = b^2/S_fins;
M_Cr = sqrt(1+8/(pi*AR));
flag_powered = 1;%(if 1, powered phase, if 0: coasting phase)

Ae = 72e-3^2*pi;
S_max = A_ref;
S_min = Ae;
kmin = S_min/S_max;
% k must be between kmin and 1.
k = 1; %depends on the presence of a boat tail or not: if k = kmin: complete boattail present; if k = 1: no boattail
S_boat = k*S_max;

%% compute state of atmosphere

[T, a, ~, rho] = atmosisa(H);

%% DRAG ESTIMATION

for i = 1 : length(Mach_Vec)
    M = Mach_Vec(i);
    v = a*M;
    q = rho*0.5*v^2;
    flag_sonic = M-1; % (if less than 0, subsonic, if more than 0: supersonic phase)
%% Wave drag

if flag_sonic > 0
Cd0_body_sharp = (1.586+1.834/M^2)*(atan2(0.5,fineness_ratio))^(1.69);
Cd0_body_hemi = 0.665*(1.586+1.834/M^2);

Cd0_finse_wave = 1.429/M_per^2*((1.2*M_per^2)^(3.5) * (2.4/(2.8*M_per^2-0.4))^(2.5) -1)*(sin(delta)*sin(delta)*cos(Lambda)*t_m_ac*b/S_Ref);
Cd0_rocket_wave = Cd0_body_sharp*(1-A_nose/A_ref)+Cd0_body_hemi*(A_nose/A_ref);
Cd0_body_wave = Cd0_rocket_wave + Cd0_fins_wave;

else

Cd0_fins_wave = 0;
Cd0_rocket_wave = 0;
Cd0_body_wave = Cd0_rocket_wave + Cd0_fins_wave;
end
Cd_wave_vec(i) = Cd0_body_wave;
%% skin friction (primarily subsonic)
% Cf = 0.032*(roughness / length_rocket)^(0.2);
% Cfc_supersonic = Cf / (1 + 0.18*M^2);
% Cd0_rocket_friction = Cfc_supersonic*(A_wet/A_ref);

Cd0_rocket_friction = 0.053*fineness_ratio*(M/q/l_rocket)^2;
Cd0_fins_friction = N_fins * (0.0133*(M/q/Cm_ac))^(0.2) * 2*S_fins / S_Ref;
Cd0_body_friction = Cd0_rocket_friction + Cd0_fins_friction;
Cd_friction_vec(i) = Cd0_body_friction;
%% base drag

if flag_sonic < 0
    % subsonic base drag
    if flag_powered == 1
        %powered phase
        Cd0_base = (1- Ae/S_boat)*(0.12+0.13*M^2);
    else
        Cd0_base = (0.12+0.13*M^2);
    end
else 
    if flag_powered == 1
        %powered phase
        Cd0_base = (1- Ae/S_boat)*0.25/M;
    else
        Cd0_base = 0.25/M;
    end
end
Cd_base_vec(i)  = Cd0_base;

%% coompute CD_tot
%Cd_fins_sup = 4*alfa^2/sqrt(M^2-1);
Cd_rocket_vec(i)= k_int*(Cd_wave_vec(i) + Cd_friction_vec(i) + Cd_base_vec(i));

end

figure(1);
plot(Mach_Vec, Cd_rocket_vec, 'DisplayName','$C_{D}$');
hold on
plot(Mach_Vec, Cd_wave_vec, 'DisplayName','$C_{Dwave}$');
plot(Mach_Vec, Cd_friction_vec, 'DisplayName','$C_{Dfriction}$');
plot(Mach_Vec, Cd_base_vec, 'DisplayName','$C_{Dbase}$');
grid on
title ('$C_{D0}$ coefficient for several Mach conditions, at altitude fixed')
xlabel('Mach [-]')
legend
% add a plot of Cd0 contributions for several Mach conditions at the same
% altitude, and then, a plot of the Cd0 durint trajectory simulation

%% NORMAL FORCE ESTIMATION

for i = 1: length(alfa_vec)
alfa = alfa_vec(i);
alfa_prime = alfa+alfa_wings;
Cn_body = sin(2*alfa)*sin(alfa/2)+eta*CDN * S/S_Ref * sin(alfa)*sin(alfa);
Cn_body_Vec(i) = Cn_body;
    if M > M_Cr
    
        Cn_wings =  S_fins/S_Ref * (sin(alfa_prime)*cos(alfa_prime)/(sqrt(M^2-1))+2*sin(alfa_prime)*sin(alfa_prime));
%         Cn_wings_alfa = S_fins/S_Ref * 4 / beta;
    
    else
        Cn_wings = S_fins/S_Ref * (abs(sin(alfa_prime)*cos(alfa_prime))/(pi*AR/2)+2*sin(alfa_prime)*sin(alfa_prime));
%         Cn_wings_alfa =  S_fins/S_Ref  * pi * AR/2;
    
    end
Cn_wings_Vec(i) = Cn_wings;
Cn_rocket_vec(i) = Cn_body + Cn_wings;
end

figure(2); 
plot(rad2deg(alfa_vec), Cn_rocket_vec);
xlim([0, 5])
grid on
title ('$C_N$ coefficient depending on the angle of attack')
xlabel('$\alpha$ [deg]')

