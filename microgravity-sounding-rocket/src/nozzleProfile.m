function y = nozzleProfile(x, R0, Rt, divAl, conAl)

m1 = -tand(conAl);
m2 =  tand(divAl);

Lc = (Rt - R0)/m1;

c1 = R0;
c2 = - m2 .* Lc + Rt;

y = (m1 .* x + c1).*(x < Lc) + (m2 .* x + c2).*(x >= Lc);

end