function [out, a, n, rho] = CEArun(pIn, ID)
% CEARUN Chamber properties of a solid propellant from NASA CEA.
%
%   [out, a, n, rho] = CEARUN(pIn, ID) writes a CEA input file for the
%   propellant identified by ID at chamber pressure pIn [bar], runs the CEA
%   executable (FCEA2.exe, Windows) and parses the thermodynamic properties
%   from the output file. It also returns the burn-rate coefficient a
%   [mm/(s bar^n)], the pressure exponent n and the propellant density rho
%   [kg/mm^3]. The design uses propellant "2.1" (AP 68% / Al 15% / HTPB 17%).
%
%   FCEA2.exe, thermo.lib and trans.lib are not distributed with this
%   repository: copy them into the cea/ folder before running run_sizing.m.

fclose('all'); % Close all open files

ceaDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'cea');
name = 'CEAtempFile'; % Name of working files created for CEA
if ~isfile(fullfile(ceaDir, 'FCEA2.exe'))
    error('CEArun:missingExecutable', ...
          'FCEA2.exe not found in %s. See the README for how to obtain NASA CEA.', ceaDir);
end

% Just low level file playing here 
numbers = '1234567890-. ';
stringP = num2str(pIn);
% Write input file
nameInp = fullfile(ceaDir, strcat(name,'.inp'));
FID     = fopen(nameInp, 'w+');

if FID < 0
    error('ERROR: .inp file does not exist\n')
end

% Writing the .inp file
fprintf(FID, 'problem\n');
fprintf(FID, '       hp  frozen  nfz=1  tcest,k=3333\n');
fprintf(FID, '   p,bar= %s\n', stringP);
fprintf(FID, ' react\n');

switch ID % Choose the propellant, various propellant considered during the project
    case "2.1"
        a = 1.2; n = 0.39; rho = 1.697631e-06; % [kg/mm^3]

fprintf(FID, '   fuel=AL(cr) wt=15 t,c=20\n');
fprintf(FID, '   oxid=NH4CLO4(I) wt=68 t,c=20\n');
fprintf(FID, '   fuel=HTPB wt=17 t,c=20 h,kj/mol=-58 C 7.075 H 10.65 O 0.223 N 0.063\n');
    case "3.1"
        a = 1.6; n = 0.41; rho = 1.697631e-06; % [kg/mm^3]

fprintf(FID, '   fuel=AL(cr) wt=15 t,c=20\n');
fprintf(FID, '   oxid=NH4CLO4(I) wt=68 t,c=20\n');
fprintf(FID, '   fuel=HTPB wt=17 t,c=20 h,kj/mol=-58 C 7.075 H 10.65 O 0.223 N 0.063\n');

    case "Fast"
        a = 1.44; n = 0.55; rho = 1.59325e-6;
       fprintf(FID, '   fuel=PBAA wt=25 t,c=20 h,kj/mol=-327 C 7.110 H 10.913 O 0.414 S 0.031 N 0.021\n');
       fprintf(FID, '   oxid=NH4CLO4(I) wt=75 t,c=20\n');
    case "Mid"
        a = 1.03; n = 0.48;rho = 1.59325e-6;
fprintf(FID, '   fuel=PBAA wt=25 t,c=20 h,kj/mol=-327 C 7.110 H 10.913 O 0.414 S 0.031 N 0.021\n');
        fprintf(FID, '   oxid=NH4CLO4(I) wt=75 t,c=20\n');
    case "Slow"
        a = 0.87; n = 0.43;rho = 1.59325e-6;
        fprintf(FID, '   fuel=PBAA wt=25 t,c=20 h,kj/mol=-327 C 7.110 H 10.913 O 0.414 S 0.031 N 0.021\n');
        fprintf(FID, '   oxid=NH4CLO4(I) wt=75 t,c=20\n');
    case "E101"

                a = 0.35; n = 0.79; rho = 1.743e-06; % [kg/mm^3]

    fprintf(FID, '   fuel=AL(cr) wt=4 t,c=20\n');
    fprintf(FID, '   oxid=NH4CLO4(I) wt=82 t,c=20\n');
    fprintf(FID, '   fuel=HTPB wt=14 t,c=20 h,kj/mol=-58 C 7.075 H 10.65 O 0.223 N 0.063\n');
    
     case "E125"
    
                    a = 0.29; n = 0.82; rho = 1.740e-06; % [kg/mm^3]
    
    fprintf(FID, '   fuel=AL(cr) wt=4 t,c=20\n');
    fprintf(FID, '   oxid=NH4CLO4(I) wt=82 t,c=20\n');
    fprintf(FID, '   fuel=HTPB wt=14 t,c=20 h,kj/mol=-58 C 7.075 H 10.65 O 0.223 N 0.063\n');

end

fprintf(FID, ' output\n');
% fprintf(FID, '      siunits short\n');
fprintf(FID, '       massf short transport\n');

fprintf(FID, ' end\n');
fclose(FID);

% Run CEA
oldDir = cd(ceaDir);                 % CEA reads and writes in its own folder
system(sprintf('echo %s| FCEA2.exe >nul', name));
cd(oldDir);

% Read output file
nameOut = fullfile(ceaDir, strcat(name,'.out'));
FID     = fopen(nameOut, 'r+');
read = 0;
out = zeros(1, 20);
k = 0;
while ~feof(FID) % Scan every line until end of file (EOF) is reached
    line = fgetl(FID); % Get current line

    if contains(line, 'MASS FRACTIONS')
        read = 0; % Condition to stop reading
    end

    if read % read out matrix
        N = length(line);
        % This remove letters from line and reads just numbers 
        for ii = N:-1:1
            if ~contains(numbers, line(ii)) 
                break
            end
        end
        line = line(ii+1:N);   
        data = sscanf(line, '%f'); % Extract actual numbers
        
        if ~isempty(data) && length(data)==1
            k = k + 1;  % Write the matrix only if acutal number are read
            out(k) = data;
        end
    end
   
    if contains(line, 'THERMODYNAMIC PROPERTIES') % Start reading, but from next line
        read = 1;
    end
end
    if FID < 0
        error('ERROR: Failure to create .out file\n')
    end
    fclose(FID); % close again all open file pointers
  
% if k == 12 % if no condensed products
%     out = [out(:,1:8), out(:,8), out(:,9:end)];
% end
end