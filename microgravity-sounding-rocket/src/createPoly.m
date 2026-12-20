function polyobj = createPoly(L, Ri, Re, x0)
    X = [0 L L 0] + x0;
    Y = [Ri Ri Re Re];
    if abs(Re-Ri) > sqrt(eps)
        polyobj1 = polyshape(X,  Y);
        polyobj2 = polyshape(X, -Y);
        polyobj = union(polyobj2, polyobj1);
    else
        polyobj = polyshape();
    end
end