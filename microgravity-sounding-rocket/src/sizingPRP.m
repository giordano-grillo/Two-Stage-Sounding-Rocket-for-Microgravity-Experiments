function sizingPRP(Ru, R0, alCon, alDiv, Pe1, F1, Imtot1, Pc1, ID1, Inozz1, ...
                                        Pe2, F2, Imtot2, Pc2, ID2, Inozz2, nozzLosses)
%SIZINGPRP Size the solid rocket motors of both stages and save data/Eng1.mat, data/Eng2.mat.
%
%   For each stage: internal ballistics and grain geometry (engineSizing),
%   nozzle mass from a mass estimation relationship plus the thrust
%   structure, 2D divergence loss, nozzle profile and its centroid.
%
%   Units as in engineSizing: pressures in MPa, thrust in kN, total impulse
%   in kNs, lengths in mm.
%
%   Note: the two-stage version of this function was missing from the
%   project archive. It was rebuilt from the single-stage version and
%   verified against the saved data (nozzle masses and nozzle centroids of
%   both stages reproduce data/Eng1.mat and data/Eng2.mat exactly).

%% First stage
[t, p, k, mprop, At, Ae, cstar, Mm, Tc, pepc, Ve, Lg, Ln, rhoProp, Ri, Ro] = ...
    engineSizing(Pe1, Ru, F1, R0, Imtot1, Pc1, ID1, alCon, alDiv);

% Mass estimation relationship: nozzle + thrust structure
mNozz = 0.256e-4*((mprop*cstar)^1.2*0.17^0.3/Pc1^0.8/t(end)^0.6/(tand(alDiv))^0.4)^0.917 ...
        + 2.55e-4*F1*1000;
divLoss = (1 + cosd(alDiv))/2;

funNoz = @(x)nozzleProfile(x, R0, sqrt(At/pi), alDiv, alCon);
A = integral(funNoz, 0, Ln);
x_cg_nozz = integral(@(x) x.*funNoz(x), 0, Ln)/A;
Inozz = Inozz1;
timestamp = matId('PRPstg1');
save('data/Eng1', "t", "mprop", "p", "At", "Ae", "cstar", ...
     "k", "Mm", "Tc", "pepc", "Ve", "Lg", "Ln", "mNozz", "rhoProp", ...
     "Ri", "Ro", "divLoss", "funNoz", "x_cg_nozz", "Inozz", ...
     "nozzLosses", "timestamp");

%% Second stage
[t, p, k, mprop, At, Ae, cstar, Mm, Tc, pepc, Ve, Lg, Ln, rhoProp, Ri, Ro] = ...
    engineSizing(Pe2, Ru, F2, R0, Imtot2, Pc2, ID2, alCon, alDiv);

mNozz = 0.256e-4*((mprop*cstar)^1.2*0.17^0.3/Pc2^0.8/t(end)^0.6/(tand(alDiv))^0.4)^0.917 ...
        + 2.55e-4*F2*1000;
divLoss = (1 + cosd(alDiv))/2;

funNoz = @(x)nozzleProfile(x, R0, sqrt(At/pi), alDiv, alCon);
A = integral(funNoz, 0, Ln);
x_cg_nozz = integral(@(x) x.*funNoz(x), 0, Ln)/A;
Inozz = Inozz2;
timestamp = matId('PRPstg2');
save('data/Eng2', "t", "mprop", "p", "At", "Ae", "cstar", ...
     "k", "Mm", "Tc", "pepc", "Ve", "Lg", "Ln", "mNozz", "rhoProp", ...
     "Ri", "Ro", "divLoss", "funNoz", "x_cg_nozz", "Inozz", ...
     "nozzLosses", "timestamp");
end
