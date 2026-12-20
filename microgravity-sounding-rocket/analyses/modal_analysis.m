% Lumped-mass beam model of the vehicle and its first bending modes.
% Standalone script with its own inputs.

%% FEM
% 2 STAGES                        ↑                ↑
%                ↑              __|_             __|_
%               L|             /L2| |---> D2    /L1| | ---> D1   
%            ____|____________/_____|__________/_____|__        __
%           /  PL+  | PARA+           |                 \     /   |
%   D      /   FAIR |  AV         L2 NOZZLE   CG   L1 NOZZLE /    |
%-------> /------0-----0----------0---0-------0-----0------0------|<---- T
%                M1   M2 ->->->->->->M3 ->->->->->->->->->M4
%                             ρ2              ρ1
%     
%                O-----x1--------x2---x3------x4---x5------x6 
%                   l1      l2      l3    l4     l5     l6
% 
%                   
%% INTRO
clc; close all; clear;
%Inertia Estimations

%% INPUT
%Rocket Parameters
R = 0.370/2;             %[m] Radius
P_cham=4*10^6;          %[Pa] Chamber Pressure

%Material Parameter
E_Al = 72*1e9;
E_HTPB = 8*1e6;


%Distances

 O=0.838;            %[m] Payload + Fairing CoG
x1=1.066;            %[m] Parachute + Avionics CoG
x2=x1+2.2;           %[m] 2nd Stage Wing+Nozzle
x3=x2+3.5;          %[m] 1st Stage Wing+Nozzle


%Beam Length
l1 = x1-O;             %[m] 
l2 = x2-x1;            %[m] 
l3 = x3-x2;            %[m]


%Masses
M1=[54.675];        %[kg] Payload+Fairing Mass
M2=[100];           %[kg] Parachute+Avionics Mass
rho2=[1800];        %[kg/m^3] 2nd Stage Density
M3=[6.349];         %[kg] 2nd Stage Nozzle Mass
rho1=[1800];        %[kg/m^3] 1st Stage Density
M4=[21.442];        %[kg] 1st Stage Nozzle
rho_fair = 2850;    %[kg/m^3] Aluminum Density

%Cross Sections
CS1 = pi*R^2;        %[m^2] Cross Section 1st Stage
CS2 = pi*R^2;        %[m^2] Cross Section 2nd Stage
CS_fair=2*pi*R*0.004;%[m^2] Cross Section fairing

%Total Mass of Distributed Mass Elements
M_l2 = CS2*l2*rho2;      %[kg] Masses of l2, l3, l4, l5
M_l3 = CS1*l3*rho1;


%Total Mass
M_Tot = (M1+M2+M3+M_l2+M_l3); %[kg]




%% Nodes
x_n = sort([O x1 x2 x3]);
ne = length(x_n)-1;
%Lengths of beams
l = zeros(1, ne);
for ii = 2:length(x_n)
l(ii-1) = x_n(ii)-x_n(ii-1);
end

EJ = [E_Al*((R+0.003)^4-R^4)*pi/64 E_HTPB*pi/4*R^4 E_HTPB*pi/4*R^4];
CS = [CS_fair CS2 CS1];
%% Local Approximation
%Mass and stiffness Matrix for each element
rho = [rho_fair rho2 rho1];

M = zeros(2*length(x_n));
K = zeros(2*length(x_n));
for ii = 1:ne
    M_sub = zeros(2*length(x_n));
    K_sub = zeros(2*length(x_n));
    
    M_sub(2*ii-1:2*ii+2,2*ii-1:2*ii+2) = rho(ii)*CS(ii)*l(ii)/420*[156      22*l(ii)     54     -13*l(ii);
                           22*l(ii) 4*l(ii)^2 13*l(ii) -3*l(ii)^2;
                           54       13*l(ii)    156     -22*l(ii);
                         -13*l(ii) -3*l(ii)^2 -22*l(ii) 4*l(ii)^2];

    K_sub(2*ii-1:2*ii+2,2*ii-1:2*ii+2) = 2*EJ(ii)/l(ii)^3*[12 6*l(ii) -12 6*l(ii); 6*l(ii) 4*l(ii)^2 -6*l(ii) 2*l(ii)^2;
                     -12 -6*l(ii) 12 -6*l(ii); 6*l(ii) 2*l(ii)^2 -6*l(ii) 4*l(ii)^2];

M = M+M_sub;
K = K+K_sub;
end
% M(1,1)=M(1,1)+M1;
% M(3,3)=M(3,3)+M2;
% M(5,5)=M(5,5)+M3; 
% M(7,7)=M(7,7)+M4;
M(1,1)=M(1,1)+M2;
M(3,3)=M(3,3)+M3;
M(5,5)=M(5,5)+M4; 
% M(7,7)=M(7,7)+M4;


%% Vibrational Modes
KoverM = M\K;
[V,omega] = eig(KoverM);
f = sqrt(diag(omega(1:end-2, 1:end-2)))/(2*pi);


