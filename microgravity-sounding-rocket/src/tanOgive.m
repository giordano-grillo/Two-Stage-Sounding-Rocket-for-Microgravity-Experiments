function y = tanOgive(x, R0, R_nose, L_nose, x_0, rho, x_t, x_a)
x = x + x_a;
y = sqrt(R_nose.^2-(x-x_0).^2).* (x <= x_t) + ...
 (sqrt(rho^2 - (L_nose-x).^2) + R0 - rho) .* (x > x_t & x < L_nose) + ...
 R0 * (x>=L_nose); 

end