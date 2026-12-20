function sizingPLD(R0, m_Scientific, x_nose, R_blunt, Ifaring, m_payload)
strDim  = load("data/STRsize.mat");
strM    = load("data/STRmass.mat");

R_ogive = (strDim.De/2 +  R0)/2; % Average diametre of ogive
%% Payload volume fitting
m_key = [5, 20,  40];
D_key = [115, 280, 280];
h_key = [100, 500, 900];

V_key = D_key.^2/4 .* h_key;

regr = fit(m_key', V_key', 'poly2');
% figure
% plot(regr, m_key, V_key, 'bx')
% grid on; hold on; 
% xlabel('Payload Mass [kg]')
% ylabel('Payload Volume [mm^3]')
V_payload = regr(m_Scientific);
% plot(m_Scientific, V_payload, 'o')

V_cylinder = V_payload*1.1; % Assuming that payload is all 
                            % in cylinder section, with margin

L_cylinder = V_cylinder / (pi* R0^2);
L_cylinder = ceil(L_cylinder/100)*100; % Rounding up the number


%% Nosecone sizing
% Input data

A_blunt = pi*R_blunt^2;
% Profile of tangent ogive 
% cfr https://en.wikipedia.org/wiki/Nose_cone_design#Spherically_blunted_tangent_ogive
rho = (R_ogive^2 + x_nose^2) * 0.5 / R_ogive;

x_0 = x_nose - sqrt((rho-R_blunt).^2-(rho-R_ogive).^2);

y_t = R_blunt * (rho - R_ogive) / (rho - R_blunt);
x_t = x_0 - sqrt(R_blunt^2-y_t^2);
x_a = x_0 - R_blunt;

L_ogive = x_nose - x_a;
L_fairing = L_ogive + L_cylinder;
L_payload = strDim.LAvionics + L_fairing;

% Nosecone CG
ogiveFun   = @(x)tanOgive(x, R_ogive, R_blunt, x_nose, x_0, rho, x_t, x_a);
surfFun_dx = @(x)tanOgivedx(x, R_blunt, x_nose, x_0, rho, x_t, x_a);

A = integral(ogiveFun, 0, L_fairing);
Aogive = integral(ogiveFun, 0, L_ogive);

x_CG_fairing = integral(@(x) x.*ogiveFun(x), ...
                 0, L_fairing)/A; % Fairing shell CG

% Lateral surface of nosecone
% cfr https://it.wikipedia.org/wiki/Solido_di_rotazione (sorry didn't find
% english link)

surfFun    = @(x) ogiveFun(x) .* sqrt(1 + surfFun_dx(x).^2);
S_nosecone = 2*pi * integral(surfFun, 0, L_fairing);
S_ogive    = 2*pi * integral(surfFun, 0, L_ogive);
m_fairing = 4.95 * (S_nosecone*1e-6)^1.15; % From MER

m_payload_empty = m_fairing + strM.mAvionics; % Mass of payload bay without actual payload

%% Saving variables

timestamp = matId('STRogive');
save('data/Payload', "timestamp", "ogiveFun", "rho", "L_ogive", "L_fairing", ...
   "L_cylinder", "L_payload", "S_ogive", "Ifaring", "m_fairing", ...
   "x_CG_fairing", "m_payload_empty", "A_blunt", "Aogive", "m_payload");

end