function [x_cg, Ixx, Mtot] = rigidModel(dx, M, Ro, Ri, L, x0, centroidVec, ...
    InertiaMoments, idxsG, idxsW, N, rhoProp, ogiveFun, nozzFun1, nozzFun2, ...
    winPol1, winPol2)

    x_cg = zeros(N+1,1);
    Ixx  = zeros(N+1,1);
    Mtot = zeros(N+1,1);

    dx = dx/N;
    piecesN = length(L);

    hold on; axis equal; grid on
    yline(0, '-.')

    Mtot(1) = sum(M);
    for ii = 1:piecesN
        switch ii
            case 1 %fairing
                fplot(@(x) ogiveFun(x), [0, x0(3)], 'b', 'LineWidth',3);
                fplot(@(x)-ogiveFun(x), [0, x0(3)], 'b', 'LineWidth',3);
            case 9  %Wing 2
                winPol2.Vertices(:,1) = winPol2.Vertices(:,1) + x0(9);
                winPol2.Vertices(:,2) = winPol2.Vertices(:,2) + Ro(9);
                winPol2a = polyshape(winPol2.Vertices, 'Simplify',0);
                winPol2a.Vertices(:,2) = - winPol2a.Vertices(:,2);
                plot(winPol2)
                plot(winPol2a)
            case 10 %Nozz 2
                fplot(@(x) nozzFun2(x - x0(10)), x0(10) + [0, L(10)], 'b', 'LineWidth',2);
                fplot(@(x)-nozzFun2(x - x0(10)), x0(10) + [0, L(10)], 'b', 'LineWidth',2);
            case 16  %Wing 1
                winPol1.Vertices(:,1) = winPol1.Vertices(:,1) + x0(16);
                winPol1.Vertices(:,2) = winPol1.Vertices(:,2) + Ro(16);
                winPol1a = polyshape(winPol1.Vertices, 'Simplify',0);
                winPol1a.Vertices(:,2) = - winPol1a.Vertices(:,2);
                plot(winPol1)
                plot(winPol1a)
            case 17 % Nozz 1
                fplot(@(x) nozzFun1(x - x0(17)), x0(17) +[0, L(17)], 'b', 'LineWidth',2);
                fplot(@(x)-nozzFun1(x - x0(17)), x0(17) +[0, L(17)], 'b', 'LineWidth',2);
            otherwise
                poly = createPoly(L(ii), Ri(ii), Ro(ii), x0(ii));
                
                plot(poly)
                CG = centroid(poly);
                if isnan(CG)
                    centroidVec(ii) = 0;
                    InertiaMoments(ii) = 0;
                else
                    centroidVec(ii) = CG;
                end
                InertiaMoments(ii) =  M(ii) / 12 .* (3 * (Ri(ii).^2 + Ro(ii).^2) + L(ii).^2);
        end
    end
    x_cg(1) = sum(M.*centroidVec) / Mtot(1);
    hSdelta = (x_cg(1) - centroidVec).^2.*M; % Huygens–Steiner theorem
    % Tweak HS components for wings
    hSdelta(idxsW) = 0.5*(2*((x_cg(1) - centroidVec(idxsW)).^2) + (L(idxsW) + Ro(idxsW).^2)).*M(idxsW);
    Ixx(1)  = sum(hSdelta + InertiaMoments); % Total inertia at launch [kg mm^3]
  
    if isempty(idxsG); return; end
    for kk = 1:N
        % Tube
        Ri(idxsG(1)) = Ri(idxsG(1)) + dx;
        
        % Rod
        Ro(idxsG(2)) = Ro(idxsG(2)) - dx;
        
        L(idxsG)  = L(idxsG) - dx;
        M(idxsG)  = rhoProp * L(idxsG) * pi .* (Ro(idxsG).^2 - Ri(idxsG).^2);
        InertiaMoments(idxsG) =  M(idxsG) / 12 .* (3 * (Ri(idxsG).^2 + Ro(idxsG).^2) + L(idxsG).^2);

        for ii = idxsG
            
            poly = createPoly(L(ii), Ri(ii), Ro(ii), x0(ii));
            plot(poly)
            CG= centroid(poly);
            if isnan(CG)
                centroidVec(ii) = 0;
            else
                centroidVec(ii) = CG;
            end

        end

        x_cg(kk+1) = sum(M.*centroidVec) / sum(M);
        hSdelta = (x_cg(kk+1) - centroidVec).^2.*M; % Huygens–Steiner theorem
        Ixx(kk+1) = sum(hSdelta + InertiaMoments); % Total inertia [kg mm^3]
        Mtot(kk+1) = sum(M);

    end
end