function sizingSTR(R0, m0Guess, ablation_ratio, rhoAblator, ...
    t_burn_marginated, mInterstage, LInterstage, LAvionics, ...
    thickStr, rhoAl)
% Code for the structural mass sizing of the rocket

eng1    = load("data/Eng1.mat");
eng2    = load("data/Eng2.mat");


% Lengths of grains                
L1 = eng1.Lg;
L2 = eng2.Lg;

% Liner ablator sizing
thermThick = ablation_ratio * t_burn_marginated;
thermThick = ceil(thermThick);
Vablator1 = L1 * pi * ((R0 + thermThick)^2-R0^2);
Vablator2 = L2 * pi * ((R0 + thermThick)^2-R0^2);

mablator1 = Vablator1 * rhoAblator;
mablator2 = Vablator2 * rhoAblator;

% Guessed avionics mass
mAvionics = 10*m0Guess^0.361;

% Structural liner mass  
Lstr1 = (eng1.Lg + eng2.Ln - LInterstage)*1.01;
Lstr2 = eng2.Lg ;

% Number rounding
Lstr1 = (ceil(Lstr1/100))*100;
Lstr2 = (ceil(Lstr2/100))*100;

RiStr = R0 + thermThick; % Internal diameter of structural tube
De = (RiStr+thickStr)*2; % External rocket radius

mstr1 = rhoAl * Lstr1 * pi * ((De/2)^2 - RiStr^2);
mstr2 = rhoAl * Lstr2 * pi * ((De/2)^2 - RiStr^2);

% Wiring sizing
Loverall1 = eng1.Ln + Lstr1 + LInterstage; 
Loverall2 = eng2.Ln + Lstr2 + LInterstage;

mStg1 = eng1.mprop + mablator1 + mstr1 + eng1.mNozz + mInterstage;
mStg2 = eng2.mprop + mablator2 + mstr2 + eng2.mNozz + mInterstage;

mWiring1  = 1.508*(Loverall1/1000)^0.25*sqrt(mStg1);
mWiring2  = 1.508*(Loverall2/1000)^0.25*sqrt(mStg2);

% Mass of wiring is applied directily to structural liner
mstr1 = mWiring1 + mstr1;
mstr2 = mWiring2 + mstr2;

% Total inert mass
mInert1 = eng1.mNozz + mstr1 + mablator1 + mInterstage;
mInert2 = eng2.mNozz + mstr2 + mablator2 + mInterstage;

% Save to variables folder
timestamp = matId('STRmass');

save('data/STRmass', "timestamp", "mInert1", ...
    "mInert2", "mAvionics", "mablator1", ...
    "mablator2", "mInterstage", "mstr1", "mstr2");

timestamp = matId('STRsize');
save("data/STRsize", "timestamp", "R0","Lstr1", "Lstr2", "thickStr",...
    "LAvionics", "LInterstage", "De", "Loverall1", "Loverall2", "thermThick");
