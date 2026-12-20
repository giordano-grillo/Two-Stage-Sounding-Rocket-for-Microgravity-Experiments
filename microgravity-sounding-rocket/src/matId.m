function out = matId(ID)
% Function to save with a .mat an Identification string useful as
% version checker

out = sprintf('%10s by %9s %s', ID, getenv('username'), char(datetime('now')));

end