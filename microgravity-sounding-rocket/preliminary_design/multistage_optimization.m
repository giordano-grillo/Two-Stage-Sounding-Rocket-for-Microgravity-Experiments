%% Multistage optimisation (preliminary design)
% Minimum-mass split between the two stages for a target Delta-V, with
% lift-off and maximum acceleration constraints (fmincon).
% Optimization Toolbox required.

clc; 
clear;
close all;  
% specific impulse
%Historical evolution (see graph) says that with aluminised HTPB we reached
%almost the peak of performance poossible with this kind of technology with
%a max value for solid propellants around 260s or little more. For this
%reason we take Isp of the 2 stages from the newest sounding rocket we
%found in literature, the VSB30 and not an interpolation of Isp of old
%rockets.
%VSB30: S31 (1st stage) + S30 (2nd stage)
% source: https://adsabs.harvard.edu/full/2003ESASP.530..137P
%Isp1 = 260.95s %mean value of the 2 reported values in page140
%Isp2 = 261.67s


dV = 2400; % computed as first approximation using parabolic motion
g0 = 9.81;
mpay= 165;
mpay_min = 135;
z  = [0.25, 0.21]; % Structural mass index (of both stages)
Is = [190   190]; % Specific impulse (of both stages)

TWR = [2 5 2.3 5]; % due to limit of 5 g acceleration
LB = [0 0 0 0]; UB = [inf inf inf inf];
x0  = [300, 300, 5e3, 1e3]; % guess masses of both stages
options = optimoptions("fmincon", 'Display', 'iter-detailed', 'MaxFunctionEvaluations', 1e4);
[x,fval,exitflag,output] = fmincon(@minfun,x0,[],[],[],[],LB,...
                                UB,@(x)nonlincon(x, g0, mpay, z, Is, TWR, dV, ...
                                                        mpay_min),options); 

[~, ~, dVguess, TWRguess] = nonlincon(x, g0, mpay, z, Is,...
                                                    TWR, dV, mpay_min);

ms = (x(1:2)) .* z;
fprintf('Total launch mass : %5.0f kg\n', sum(ms) + sum(x(1:2)) + mpay);

index_avg = sum(ms) / sum(x(1:2));

T = x(3:4);

Itot = Is * g0 .* (x(1:2) - ms)/1000

function J = minfun(x)

%     x(1) = M1
%     x(2) = M2

      J = sum(x(1:2));

end

function [c, ceq, dVguess, TWRguess] = nonlincon(x, g0, mpay, z, is, TWR, dV, mpaymin)

%     x(1) = M1
%     x(2) = M2

    ceq = 0;
      
    ms = z.*x(1:2);
    mp = x(1:2) - ms;

    M = zeros(4, 1);
    M(1) = sum(x(1:2)) + mpay;
    M(2) = M(1) - mp(1);
    M(3) = M(2) - ms(1);
    M(4) = M(3) - mp(2);
    dVguess = is(1) * g0 * log((M(1)) / (M(2))) + ...
              is(2) * g0 * log((M(3)) / (M(4)));
   
    M([2,4],:) = M([2,4],:) - mpay + mpaymin;
    TWRguess = [x(3); x(3); x(4); x(4)] ./ M ./g0;

      c = [dV - dVguess;
           TWR(1) - TWRguess(1);
           TWRguess(2) - TWR(2);
           TWR(3) - TWRguess(3);
           TWRguess(4) - TWR(4)];

end
