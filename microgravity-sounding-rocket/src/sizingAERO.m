function sizingAERO(k_int, cd_n, eta, CN_alfa_body, N_fins1, cr1, ct1, b1,...
           delta_fin1, m_wing1, IxxWing1, IzzWing1, N_fins2, cr2, ct2, b2,...
           delta_fin2, m_wing2, IxxWing2, IzzWing2)


%% Coefficients

timestamp = matId('AERCdCn');
save('data/aerocoeff',"k_int", "eta", "cd_n", "CN_alfa_body", "timestamp");

%% first stage geometry
%fin data: trapezoid
N_fins = N_fins1; 
cr     = cr1; 
ct     = ct1;
b      = b1;
delta_fin = delta_fin1;

[lambda_le, s_fin, tr, c_mac, ar_fin, t, pol, xc, yc] = ...
                            wingFeatures(cr1, ct1, b1);

m_wing = m_wing1;
IxxWing = IxxWing1;
IzzWing = IzzWing1;

% plot(pol); hold on 
% axis equal
% yline(0, '-.')
% plot(xc, yc, 'o')

timestamp = matId('AERstg1');
save('data/aero1stage', "N_fins", "m_wing", "IxxWing", "IzzWing", ...
    "cr", "ct", "b", "s_fin", "tr", "c_mac", "t", "pol", "lambda_le", ...
    "delta_fin", "ar_fin", "xc", "yc", "timestamp");

%% second stage geometry
%fin data: trapezoid
N_fins = N_fins2; %no of double fins
cr     = cr2;  % mm, root chord 
ct     = ct2; %mm, tip chord
b      = b2; %mm, span of the 2 fins
delta_fin = delta_fin2; %deg, sectional angle of fin   

[lambda_le, s_fin, tr, c_mac, ar_fin, t, pol, xc, yc] = ...
    wingFeatures(cr2, ct2, b2);
% Features from solidworks, for each wing
m_wing  = m_wing2;
IxxWing = IxxWing2;
IzzWing = IzzWing2;

% plot(pol); hold on 
% axis equal
% yline(0, '-.')
% plot(xc, yc, 'o')

save('data/aero2stage', "N_fins", "m_wing", "IxxWing", "IzzWing", ...
    "cr", "ct", "b", "s_fin", "tr", "c_mac", "t", "pol", "lambda_le", ...
    "delta_fin", "ar_fin", "xc", "yc", "timestamp");

end