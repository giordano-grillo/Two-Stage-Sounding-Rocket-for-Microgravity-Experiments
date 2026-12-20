function [t, p, k, mp, At, Ae, cstar, Mm, Tc, pepc, Ve, Lg, Ln, rho, ri, ro] = ...
    engineSizing(Pe, Ru, F, R0, ImTot, Pc, ID, alCon, alDiv)
% Function to size solid rocket motor
%
% Grain trasversal section
%               0   |Ri   |Ro |R0 
%     burn dir  V   V     V   V _0_
% |---<     >---|---|  :  |---|   |      
% |---<     >---|---|  :  |---|   |
% |---<     >---|---|  :  |---|   L
% |---<     >---|---|  :  |---|   |
% |---<     >---|---|  :  |---|   |
% |---<     >---|---|__:__|---|  _^_
%                       |x
% INPUT
% Pe : [MPa] Exit pressure at start of burn
% Ru : [J/(K mol)] Universal gas coefficient
% F  : [kN] Design thrust at start of burn
% R0 : [mm] External radius fo grain
% ImTot : [kNs] Total needed impulse
% Pc : [MPa] Chamber pressure at start of burn
% ID : string ID of the propellant
% alCon : [deg] Convergent aperture angle
% alDiv : [deg] Divergent aperture angle
%
% OUTPUT
% t : [s] Initial and final time of burn
% p : [MPa] Initial and final chamber pressure
% k : [-] Heat ratio
% mp : [kg] Mass of propellant
% At : [mm^2] Throat area
% Ae : [mm^2] Exit area
% cstar : [m/s] Characteristic speed
% Mm : [kg/mol] Molar mass
% Tc : [K] Chamber temperature
% pepc : [-] Ratio of exit pressure over chamber pressure
% Ve : [m/s] Exit velocity
% Lg : [mm] Length of the grain
% Ln : [mm] Length of the nozzle
% rho: [kg/mm^3] Density of the propellant
% ri : [mm] Radius of the rod
% ro : [mm] Radius of the tube

% Let's call the CEA code
[data, a, n, rho] = CEArun(Pc*10, ID);

% Data from CEA
Tc  = data(2);      
Mm  = data(8);  
Cp  = data(18);

R = Ru/Mm*1000;
Cp = Cp*1000;
k = Cp / (Cp - R);
GAMMA = sqrt(k .* (2 ./ (k + 1)).^((k + 1)./(k - 1)));
cstar = sqrt(R*Tc)/GAMMA;

% Nozzle parameters, all calcuation in optimal expansion at the adaptation
% altitude
pepc = Pe/Pc;

PePc = pepc^((k-1)/k); % Pressure ratio and specific 
                       % heat ratio to save calculation
Cf   = sqrt(2*k^2/(k-1)*(2/(k+1))^((k+1)/(k-1))*(1 - PePc)); %thrust coefficient
At   = (F * 1000 / Pc / Cf);
Isp  = Cf * cstar / 9.81;
% Ve   = sqrt(2*Tc * R * k / (k-1)*(1- PePc)); 
Ve = Isp * 9.81;
expRat = ((k+1)/2)^(1/(k-1)) * (Pe/Pc)^(1/k) * sqrt((k+1)/(k-1)*(1-PePc));
Ae = At / expRat;
mp = ImTot*1000 / Isp / 9.81;

Vprop = mp / rho; % Volume of propellant
 
mdot = F * 1000 / Isp / 9.81; % Initial mass flow rate
rb = a * (Pc*10) ^ n;            % Initial rate of burn
Abreq = mdot / rho / rb;    % Required area to attain initial rate of burn


x = fsolve(@(x)fzeroTest(x, Vprop, Abreq, R0), R0/2, optimoptions('fsolve', 'SpecifyObjectiveGradient',true));

% Extracting data
ri = x; % Inner radius
ro = R0 - x; % Outer radius 
   
AburnEnd = (R0^2-ro^2+ri^2)*pi; % End grain area at start of burn

% Exit and throar radius
Re = sqrt(Ae/pi);
Rt = sqrt(At/pi);

Lg = Vprop/AburnEnd; % Total length of grain
Ln = (Re - Rt)/tand(alDiv) +...
     (R0 - Rt)/tand(alCon); % Total length of nozzle

% Simulation of burning
odeopt = odeset('RelTol',1e-12,'Events', @(t, y)burnout(t, y, R0), 'MaxStep', 0.1);
[t, y] = ode15s(@(t, y)internalBallistic(t, y, a, n, R0, At, rho, cstar),...
[0 200], [ro, ri, Lg], odeopt);
% note that y returns some geometry peculiar length at each time step

p = zeros(2, 1);

% Initial conditions
[~, p(1)] = internalBallistic(t(1), y(1,:), ...
         a, n, R0, At, rho, cstar);
% Final conditions
[~, p(2)] = internalBallistic(t(end-1), y(end-1,:), ...
         a, n, R0, At, rho, cstar);

t = t([1, end-1]); % Initial and final time of burn

fprintf('Initial chamber pressure: %5.2f MPa\n', p(1))
fprintf('Final chamber pressure  : %5.2f MPa\n', p(end))
fprintf('Coefficient of thrust   : %5.3f\n', Cf)
fprintf('Characteristic velocity : %5.0f m/s\n', cstar)
fprintf('Specific impulse        : %5.0f s\n', Isp)
fprintf('Mass of propellant      : %5.1f kg\n', mp);
fprintf('Throat radius           : %5.1f mm\n', Rt)
fprintf('Exit radius             : %5.1f mm\n', Re)
fprintf('Outer radius            : %5.1f mm\n', ro)
fprintf('Inner radius            : %5.1f mm\n', ri)
fprintf('Grain length            : %5.0f mm\n', Lg)
fprintf('Nozzle length           : %5.1f mm\n', Ln)
fprintf('Time of burning         : %5.1f s\n', t(2))
end



function [X, dX] = fzeroTest(x, Vprop, Abreq, R0)


 X = x.^2 - 0.5*Abreq/R0/pi * x + 0.5*Vprop/pi/R0; 
 dX = 2*x - 0.5*Abreq/R0/pi;

end
function [dy, p] = internalBallistic(~, y, a, n, R0, At, rho, cstar)
    % Simulation of burning of rod and tube

    % All distances, areas and volume in mm, mm^2, mm^3, density in kg/mm^3, 
    % a in mm/(s Mpa^2), only cstar in m/s. Pressures in MPa.
    
    %y(1) = outer tube (ro->)
    %y(2) = inner rod  (ri-<)
    %y(3) = grain height (h^)
    
    % Checks to avoid to burn too much

    y(1) = min(y(1), R0); % Outer tube to never exceed external radius
    y(2) = max(y(2), 0); % Inner tube to never exceed inner rod
    y(3) = max(y(3), 0);  % Height to never exceed total height
    

    % Compute total area of burning

    if y(1) < R0 % Outer grain
        Ab1a = (R0^2 - y(1)^2)*pi; 
        Ab1b = 2*y(1)*pi*y(3); 
    else
        Ab1a = 0;  Ab1b = 0; % If the tube is expired do not count its area
    end
    
    if y(2) > 0 % Inner grain
        Ab2a = (y(2)^2)*pi;
        Ab2b = 2*y(2)*pi*y(3);
    else
        Ab2a = 0;  Ab2b = 0; % Same for the rod
    end

    Ab = Ab1a + Ab1b + Ab2a + Ab2b; %Total burning area



    % Compute pressure in chamber 

    % This equation to work needs:
    % Ab and At in same units
    % cstar in m/s
    % a in mm/(s bar^n)
    % rho in kg/(mm^3)
    % The output p is in MPa
    p =  (Ab/At*cstar*a*rho*10)^(1/(1-n)); %[bar]
    
    rb = a * p^n; % regression rate
    p = p/10; %[bar2MPa]

    % Compute burning speed
    dy = [rb*(y(1)<R0); % Speed of regression, the check are to stop it
         -rb*(y(2)>0); % if a coordinate is spent
         -rb*(y(3)>0)];

end

function [val, ister, dir] = burnout(~, y, R0)
    % Function to stop the burning simulation (so the ode) if the grain is spent
    % To get more info write in command window "doc ode event location"

    % Conditions to keep the engine on:
    val = [(y(1) < R0 || y(2) > 0); % if end area is still present
          y(3)];                     % If the length is different than zero
    
    % Both conditions will trigger ode stop and can be approached from both
    % directions
    ister = [1; 1]; dir = [0; 0];

end