# NASA CEA executable

`src/CEArun.m` calls the NASA Chemical Equilibrium with Applications (CEA) program to compute the combustion properties of the propellant. The executable is not distributed with this repository.

To re-run `run_sizing.m`, obtain CEA from NASA (Glenn Research Center) and copy these files into this folder:

- `FCEA2.exe`
- `thermo.lib`
- `trans.lib`

The CEA input and output files (`CEAtempFile.inp`, `CEAtempFile.out`) are written here as well. The final design data are already stored in `data/`, so the flight simulation and the Monte Carlo analyses do not need CEA.
