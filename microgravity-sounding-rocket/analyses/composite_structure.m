% Preliminary sizing of the filament-wound CFRP casing: flight loads along
% the vehicle, classical lamination theory, netting analysis and buckling.
% Standalone script with its own inputs. Optimization Toolbox required.

%% COMPOSITE STRUCTURE ANALYSIS
% 2 STAGES                        ↑                ↑
%                ↑              __|_             __|_
%               L|             /L2| |---> D2    /L1| | ---> D1   
%            ____|____________/_____|__________/_____|__   __
%           /  PL+  | PARA+                             \/   |
%   D      /   FAIR |  AV     L2+NOZZLE       L1+NOZZLE |    |
%-------> 0------0-----0----------0--------------- 0---------|<---- T
%                M1   M2 ->->->->-M3 ->->->->->->->M4
%                             ρ2            ρ1
%     
%         O-----x1-----x2---------x3---------------x4------x5 
%            l1     l2      l3         l4              l5
% 
%                   
% REFERENCE SYSTEM FOR COMPOSITE BENDING
%                                           
%                                          ↑ y
%      _ _ _ _ _ __________________________|
%                                       /  |\
%                                      /   | \
%                                     |    ---|---> x  
%                                      \     /
%    _ _ _ _ _ _________________________\___/

%% Intro
clc; clear; close all;
fminop = optimoptions("fmincon","FunctionTolerance",1e-12, "Algorithm","sqp");
n = 70;

%% Data
%Factor of Safety
%FoS = 1.5;               %[~]
%Rocket Parameters
R = 0.165;               %[m] Radius
P_cham=6*10^6;           %[Pa] Chamber Pressure

%Material Parameter--Carbon Composite
sigma_ult = 2.48*1e9; %[Pa] Ultimate Carbon Fiber Strenght (Celion 3000)
Exx = 150*1e9;
Eyy = 10*1e9;
Gxy = 4.5*1e9;
nu_xy = 0.3;
th = 5*1e-4;            %[m] Medium Layer Thickness
CSA = 0.500*1e-6;       %Cross Sectional Area
sigma_y_epoxy = 1e7;    %[Pa] Flexural Epoxy Resistance

%Machining Parameters
W = 5*1e-3;  
Spool = 2;

%Distances
 O=0;              %[m] Beginning of Rocket
x1=0.9;            %[m] CoG of PL+Fairing 
x2=1.1;            %[m] Parachute + Avionics CoG
x3=3.3;            %[m] 2nd Stage Nozzle+Wing
x4=6.8;            %[m] 1st Stage Wing+Nozzle
x5=7;              %[m] End of Rocket

%Beam Length
l1 = x1-O;             %[m] 
l2 = x2-x1;            %[m] 
l3 = x3-x2;            %[m]
l4 = x4-x3;            %[m]
l5 = x5-x4;            %[m]

%Masses
M1=54.67;          %[kg] Payload+Fairing Mass
M2=100;            %[kg] Parachute+Avionics Mass
rho2=1800;         %[kg/m^3] 2nd Stage Density
M3=6.35;           %[kg] 2nd Stage Nozzle Mass
rho1=1800;         %[kg/m^3] 1st Stage Density (Filament Winding Material)
M4=21.4;           %[kg] 1st Stage Nozzle


%Cross Sections
CS1 = 2*pi*R*0.0025;  %[m^2] Cross Section 1st Stage
CS2 = pi*R^2;         %[m^2] Cross Section 2nd Stage
%Longitudinal density
rho1_l = rho1*CS1;
rho2_l = rho2*CS2;
%Stage Mass
MS1 = rho1_l*l4;
MS2 = rho2_l*l3;
%Total Mass
M_Tot = (M1+M2+M3+M4+rho1*CS1*(l4)+rho2*CS2*(l3)); %[kg]



%Forces
D=14000;        %[N] Drag
D1=0;           %[N] 1st Stage Fin Drag
D2=0;           %[N] 2nd Stage Fin Drag
L=30;           %[N] Body Lift
L2=200;         %[N] 2nd Stage Wing Lift
L1=500;         %[N] 1st Stage Wing Lift
T=51000;        %[N] Thrust

%% Preliminary Computations
%Baricntre Computation: 
x_cg_l3 =x2+l3/2;    %Distributed Mass CG
x_cg_l4 = x3+l4/2;

%CG Vector
xx_cg = [O 0 x1 0 x2 x_cg_l3     x3 x_cg_l4     x4 0 x5];
MM =    [0 0 M1 0 M2 rho2*l3*CS2 M3 rho1*l4*CS1 M4 0 0];   %[Vector of Masses]
%Computation
x_cg = 1/M_Tot*sum(xx_cg.*MM);

%Resulting Moment @ cg
RM_cg =  [0 L 0 L2 L1 0]*([O x1 x2 x3 x4 x5]-x_cg)';

%Inertia Moment of Rocket
I1 = MS1/12*(3*R*(R+0.0025)+l4^2);         %[kg m^2] Axial 1st Stage 
I2 = MS2/12*(3*R^2+l3^2);                  %[kg m^2] Axial 2nd Stage

%[kg*m^2] Total Inertia
I_r = M1*(x1-x_cg)^2+(M2)*(x2-x_cg)^2+(M3)*(x3-x_cg)^2+(M4)*(x4-x_cg)^2 ...
      +I1+MS1*(x_cg-x_cg_l4)^2+I2+MS2*(x_cg-x_cg_l3)^2;     


%Gravitational Constant
g = 9.81;        %[N/kg]


%[~] Body Transversal Acceleration
ng=(T-D-D1-D2)/M_Tot/g; %Axial
lg=(L1+L2+L)/M_Tot/g;   %Lateral

%[rad/s^2]Rotational Acceleration
omega_dot=RM_cg/I_r;


%% Burst Loads

%Burst assuming a 45° Laminate
[TH_burst, N_tot_Burst, n_helic, n_hoop, t_helic, t_hoop] =...
    Netting(deg2rad(45), 6*1e6, 0.15, W, Spool, CSA,sigma_ult,0);

%Single Filament Winding Layer Thickness
th_FW = TH_burst/N_tot_Burst; 


%% Load Calculation
%Lamination chosen from Burst is:
%[45 -45 90 -45 45]°

[K,TH_layup] = CLT(N_tot_Burst, Exx, Eyy, Gxy, nu_xy,th_FW , deg2rad([-45 45 90 45 -45]));

%% Bursting Rateo
Rateo_Burst = TH_burst/TH_layup;

%% Axial Forces

nx2 = pi*R^2*rho2*ng*g;
nx1 = 2*pi*R*0.0025*ng*g*rho1;

N1 = M1*ng*g;        %Mass Forces 
N2 = M2*ng*g;
N3 = M3*ng*g;
N4 = M4*ng*g;

%Forces on Nodes
F_N = [-D -N1 -N2 -D2-N3 -D1-N4+T 0];

%Distributed Forces
nx = [0 0 -nx2 -nx1 0];

%Beams: l1          %Nodes
N(1)=F_N(1);        %l1(0)
N(2)=N(1)+nx(1)*l1; %l1(x1)
%l2
N(3)=N(2)+F_N(2);    %l2(0)
N(4)=N(3)+nx(2)*l2;  %l2(x2)
%l3
N(5)=N(4)+F_N(3);    %l3(0)
N(6)=N(5)+nx(3)*l3;  %l3(x3)
%l4
N(7)=N(6)+F_N(4);    %l4(0)
N(8)=N(7)+nx(4)*l4;  %l4(x4)
%l5
N(9)=N(8)+F_N(5);        %l5(0)
N(10)=N(9)+nx(5)*l5;     %x5(x5)

%Plot
figure(1)
plot([O,x5],[0,0], '-.k', 'LineWidth',1.5);
hold on
grid on
plot([O,O, x1, x1, x2,x2, x3,x3, x4,x4, x5, x5], [0,N,0], 'LineWidth',1.5)
xlim([O-0.1*(x5-O), x5+0.1*(x5-O)])
plot([O, x1, x2, x3, x4, x5], zeros(6,1), '.', 'MarkerSize',15);

%% Shear Forces
    
qx1 = rho1_l*lg*g;%[N/m]
qx2 = rho2_l*lg*g;%[N/m]

qrx1 = omega_dot*rho1_l;    %[N/m^2]
qrx2 = omega_dot*rho2_l;    %[N/m^2]


Q1 = M1*(lg*g-omega_dot*(x_cg-x1));               %Mass Forces 
Q2 = M2*(lg*g-omega_dot*(x_cg-x2));
Q3 = M3*(lg*g-omega_dot*(x_cg-x3));
Q4 = M4*(lg*g-omega_dot*(x_cg-x4));


%Forces on Nodes
F_Q = [0 +L-Q1 -Q2 +L2-Q3 +L1-Q4 0 ];


%Distributed Forces
qx =  [0 0  -qx2 -qx1  0];      %Translational
% qx =zeros(6,1);
qrx = [0 0 qrx2 qrx1 0];      %Centrifugal


%Beams: l1          %Nodes
Q(1:n)=            -F_Q(1)-qx(1)*xx(l1,n)-qrx(1)*(xx(l1,n)*x_cg-0.5*(xx(x1,n,O ).^2-O^2 )); %l1(x1)
%l2
Q(n+1:2*n)=  Q(end)-F_Q(2)-qx(2)*xx(l2,n)-qrx(2)*(xx(l2,n)*x_cg-0.5*(xx(x2,n,x1).^2-x1^2));  %l2(x2)
%l3
Q(2*n+1:3*n)=Q(end)-F_Q(3)-qx(3)*xx(l3,n)-qrx(3)*(xx(l3,n)*x_cg-0.5*(xx(x3,n,x2).^2-x2^2));  %l3(x3)
%l4
Q(3*n+1:4*n)=Q(end)-F_Q(4)-qx(4)*xx(l4,n)-qrx(4)*(xx(l4,n)*x_cg-0.5*(xx(x4,n,x3).^2-x3^2));  %l4(x4)
%l5
Q(4*n+1:5*n)=Q(end)-F_Q(5)-qx(5)*xx(l5,n)-qrx(5)*(xx(l5,n)*x_cg-0.5*(xx(x5,n,x4).^2-x4^2)); %x5(x5)



%Plot
figure(2)
subplot(2,1,1)
plot([O,x5],[0,0], '-.k', 'LineWidth',1.5);
hold on
grid on

plot([O+xx(l1,n) x1+xx(l2,n) x2+xx(l3,n) x3+xx(l4,n) x4+xx(l5,n)], Q, 'LineWidth',1.5)
xlim([O-0.1*(x5-O), x5+0.1*(x5-O)])
plot([O, x1, x2, x3, x4, x5], zeros(6,1), '.', 'MarkerSize',15);


%% Bending Moment

BM = cumtrapz([O+xx(l1,n) x1+xx(l2,n) x2+xx(l3,n) x3+xx(l4,n) x4+xx(l5,n)],Q);

subplot(2,1,2)
plot([O,x5],[0,0], '-.k', 'LineWidth',1.5);
hold on
grid on
plot([O+xx(l1,n) x1+xx(l2,n) x2+xx(l3,n) x3+xx(l4,n) x4+xx(l5,n)], BM, 'LineWidth',1.5)
xlim([O-0.1*(x5-O), x5+0.1*(x5-O)])
plot([O, x1, x2, x3, x4, x5], zeros(6,1), '.', 'MarkerSize',15);


%% Bending Sizing
% Sized on the theta=90° ply, an isotropic vessel of resin is capable of
% sustaining the load
I_area = pi*((R+TH_layup)^4-R^4);

th_bending = max(abs(BM))*1.5/(pi*R^2*sigma_y_epoxy);
Rateo_Bend = th_bending/TH_layup;

%% Buckling Loads
[var, fval] = fmincon(@(var) Obj_Buck(var, pi/4, Exx, Eyy, Gxy, nu_xy, TH_burst/N_tot_Burst,T,l4,R),...
    [2 pi/4], [], [], [], [], [1 0], [30 pi], [], fminop);

N_x = Buckling(K,L,R);

Rateo_Buck = T*1.5/N_x;

%% Extrapolated FoS

FoS = 1/sqrt(Rateo_Bend^2+Rateo_Burst^2+Rateo_Buck^2)


%% Functions
function [K, TH]=CLT(N, Exx, Eyy, Gxy, nu_xy, th, alpha, alpha_mid)
%%CLASSICAL LAMINATION THEORY%%%%%%
%%NOTE:
%%OUTPUTS MATRIX IN VOIGT FORM->2*Gxy


nu_yx =Eyy/Exx*nu_xy;

N = ceil(N);
if length(alpha)~=1
N=length(alpha);
end
theta = zeros(N,1);             %Ply Angles
K =  zeros(6,6);
TH = N*th;                      %Total Thickness
Z = (0:N)*th-TH/2;              %Height from Ground

if length(alpha)==1
if N/2==fix(N/2)
for ii = 1:2:N/2                %Even Number of Plies
    theta(ii) = alpha;
end
for ii = 2:2:N/2
    theta(ii) = -alpha;
end
theta(N/2+1:end)=-theta(1:N/2);
else                           %Odd Number of Plies
    if nargin == 8
        theta(ceil(N/2))=alpha_mid;
    else
        theta(ceil(N/2))=alpha;
    end

    for ii = 1:(N-1)/2
    theta(ii) = alpha;
    theta(N-ii+1)=-alpha;
    end
end

else 
theta = alpha;
end

Q = [Exx/(1-nu_xy*nu_yx),      nu_xy*Eyy/(1-nu_xy*nu_yx) 0;
     nu_yx*Exx/(1-nu_xy*nu_yx) Eyy/(1-nu_yx*nu_xy)       0;
     0                             0             Gxy];

R = diag([1 1 2]);


    for ii = 1:N
T = [cos(theta(ii))^2                   sin(theta(ii))^2               2*sin(theta(ii))*cos(theta(ii));
     sin(theta(ii))^2                   cos(theta(ii))^2              -2*sin(theta(ii))*cos(theta(ii));
     -sin(theta(ii))*cos(theta(ii))    sin(theta(ii))*cos(theta(ii)) cos(theta(ii))^2-sin(theta(ii))^2];


Q_i = T\Q*R*T;

A_i = Q_i*th;
B_i = 1/2*Q_i*(Z(ii+1)^2-Z(ii)^2);
D_i = 1/3*Q_i*(Z(ii+1)^3-Z(ii)^3);

K_i = zeros(6,6);
K_i(1:3,1:3)=A_i;
K_i(1:3,4:6)=B_i;
K_i(4:6,1:3)=B_i;
K_i(4:6,4:6)=D_i;

K = K+K_i;
    end

end



function [TH, N, n_helic, n_hoop, t_helic, t_hoop] =Netting(alpha, P, R, W, Spool, CSA,sigma_ult,fmin)
N_helic = P*R;
N_hoop = P*R/2;
t_helic = N_helic/(2*sigma_ult*cos(alpha)^2);
t_hoop = (N_helic-N_hoop*tan(alpha)^2)/sigma_ult;

TH = t_helic/0.65+t_hoop/0.6;

if fmin == 1
TH = abs(TH);
end 

n_helic = t_helic*W/(Spool*CSA);
n_hoop = t_hoop*W/(Spool*CSA);


if fmin == 0
n_helic = ceil(n_helic);
n_hoop =  ceil(n_hoop);
end

N = n_helic+n_hoop;

end


function N_x = Buckling(K,L,R)
m=0;
n=1;
A = K(1:3,1:3); D=K(4:6,4:6); B=K(1:3,4:6); 
AA=zeros(3,3);
AA(1,1)=A(1,1)*(m*pi/L)^2+A(3,3)*(n/R)^2;
AA(2,2)=A(2,2)*(n/R)^2+A(3,3)*(m*pi/L)^2;
AA(3,3)=D(1,1)*(m*pi/L)^4+D(3,3)*(m*pi/L)^2*(n/R)^2+D(2,2)*(n/R)^4+...
    A(2,2)/R^2+2*B(2,2)/R*(n/R)^2+2*B(1,2)/R*(m*pi/L)^2;
AA(1,2)=(A(1,2)+A(3,3))*m*pi*n/(L*R);
AA(2,1)=AA(1,2);
AA(2,3)=(B(1,2)+2*B(3,3))* (m*pi/L)^2*n/R+(A(2,2)*n)/R^2+B(2,2)*(n/R)^3;
AA(3,2)=AA(2,3);
AA(1,3)=AA(1,2)*m*pi/(R*L)+B(1,1)*(m*pi/L)^3+(B(1,2)+2*B(3,3))*m*pi/L*(n/R)^2;
AA(3,1)=AA(1,3);

N_x=(L/pi)^2*det(AA(1:3,1:3))/det(AA(1:2,1:2))*0.65;
end

function J = Obj_Buck(var, alpha, Exx, Eyy, Gxy, nu_xy, th,Fx,L,R)
N=var(1);

[K, ~]=CLT(N, Exx, Eyy, Gxy, nu_xy, th, alpha);
N_x = Buckling(K,L,R);

J = abs(N_x-Fx);
end

function [x] = xx(l,n, l0)
x = linspace(0,l,n);
if nargin == 3
    x = linspace(l0, l,n); 
end
end

% function [Q_i, T, R] = Qi_T_Comp(Exx, Eyy, Gxy, nu_xy,theta)
% nu_yx =Eyy/Exx*nu_xy;
% 
% Q = [Exx/(1-nu_xy*nu_yx),      nu_xy*Eyy/(1-nu_xy*nu_yx) 0;
%      nu_yx*Exx/(1-nu_xy*nu_yx) Eyy/(1-nu_yx*nu_xy)       0;
%      0                             0             Gxy];
% 
% R = diag([1 1 2]);
% 
% T = [cos(theta)^2                   sin(theta)^2               2*sin(theta)*cos(theta);
%      sin(theta)^2                   cos(theta)^2              -2*sin(theta)*cos(theta);
%      -sin(theta)*cos(theta)    sin(theta)*cos(theta) cos(theta)^2-sin(theta)^2];
% 
% 
% 
% Q_i = T\Q*R*T;
% end