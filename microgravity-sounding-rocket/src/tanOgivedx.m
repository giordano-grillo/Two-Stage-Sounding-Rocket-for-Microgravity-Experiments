function y = tanOgivedx(x, R_nose, L_nose, x_0, rho, x_t, x_a)
x = x + x_a;
y = (x_0 - x)./sqrt(R_nose.^2-(x-x_0).^2).* (x <= x_t) + ...
 (L_nose - x)./sqrt(rho^2 - (L_nose-x).^2) .* (x > x_t & x < L_nose) + ...
 0 * (x>=L_nose); 

end