function [lambda_le, s_fin, tr, c_mac, ar_fin, t, pol, xc, yc] = wingFeatures(cr, ct, b)
 
lambda_le = atand((cr - ct)/ b*2);
s_fin = 0.5*(b/2)*(ct+cr); %mm^2 area of the fin
tr = ct/cr; % taper ratio
c_mac = (2/3)*cr*(1+tr+tr^2)/(1+tr); %mm, mean aerodynamic chord (MAC)
t = 0.04*c_mac; % mm thickness- Generally 4-6% of MAC

ar_fin = (b^2)/s_fin; %Aspect Ratio of the fin
wingX = [0 (-ct + cr), cr, cr] - cr;
wingY = [0, b/2, b/2, 0];
pol = polyshape(wingX, wingY);
[xc, yc] = centroid(pol);
