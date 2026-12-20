# **µExpress: Two-Stage Sounding Rocket for Microgravity Experiments**
 
µExpress is the conceptual design of a two-stage solid-propellant sounding rocket that carries a 50 kg microgravity capsule above 200 km and recovers it under parachutes. It was developed by an eight-student team, *laMASA*, for the **Launch Systems** course at Politecnico di Milano (A.Y. 2022-23). The work covers the vehicle from customer requirements to a Monte Carlo assessment of the flight.

**My role:** Lead System Engineer. I coordinated the subsystem work and verified the technical results of each analysis, re-running those whose outputs looked inconsistent.
 
![Concept of operations](microgravity-sounding-rocket/results/concept_of_operations.png)
 
## Customer requirements
 
| Requirement | Value |
|---|---|
| Payload | 50 kg (20 kg capsule structure and 30 kg experiment) |
| Apogee | At least 200 km |
| Maximum acceleration | 5 g |
| Microgravity quality | Below 10⁻⁵ g axial and 10⁻⁶ g lateral |
| Recovery | Capsule landing within 150 km of the launch pad, at no more than 10 m/s |
 
## Vehicle
 
| Item | Value |
|---|---|
| Architecture | Two solid-propellant stages and an unpowered capsule, four fins per stage |
| Size and mass | 6.6 m long, 345 mm in diameter, about 900 kg at lift-off |
| Propellant | AP 68% / Al 15% / HTPB 17%, rod-and-tube grain with a regressive thrust profile |
| First stage | 458 kg of propellant, 43 kN initial thrust, 23.8 s burn, sea-level nozzle (Isp 218 s) |
| Second stage | 139 kg of propellant, 16.5 kN initial thrust, 25.1 s burn, nozzle adapted at 13 km (Isp 263 s) |
| Structure | Filament-wound carbon-fibre casing |
| Recovery | Supersonic hemisflo drogue and a reefed ringsail main parachute |
 
The low initial chamber pressure (15 bar) and the regressive grain keep the acceleration within 5 g, which no off-the-shelf motor could combine with a 200 km apogee.
 
| Exploded view | Grain sections |
|---|---|
| ![Exploded view of the vehicle](microgravity-sounding-rocket/results/vehicle_exploded_view.png) | ![Rod-and-tube grain sections](microgravity-sounding-rocket/results/grain_sections.png) |
 
## Approach
 
1. **Preliminary design.** A baseline Delta-V of about 3,100 m/s comes from a surface fitted to historical sounding rockets. A multistage optimisation then splits the mass between the stages under the 5 g limit. An analytical sensitivity study found that four parameters account for 85% of the apogee sensitivity: launch mass, propellant mass of each stage and first-stage specific impulse. The design drivers were ranked with a House of Quality.
2. **Subsystem sizing** (`run_sizing.m`). Combustion properties come from NASA CEA (frozen flow). The grain internal ballistics are integrated until burnout to give the burn time and the chamber pressure at ignition and burnout. The conical nozzles use 45° and 15° half-angles. Mass estimation relationships give the nozzle, wiring and avionics masses. The script also sizes the payload bay with its tangent-ogive nose and the fins, and it computes the mass, centre-of-gravity and inertia history of both stages.
3. **Flight simulation** (`run_nominal_flight.m` and `model/trajectory_sim.slx`). A planar 3-DoF rigid-body model over a flat, non-rotating Earth, with the 1976 COESA atmosphere. The vehicle leaves an 87° launch rail. The second stage ignites 0.5 s after first-stage burnout, and the capsule separates 30 s after second-stage burnout to reduce drag losses. Drag and normal force act on the body and fins. At high altitude and during re-entry the vehicle is treated as a point mass with a constant drag coefficient, and the parachute forces depend on Mach number and canopy inflation.
4. **Monte Carlo analysis.** The four most influential parameters and the rail angle are sampled with a Latin hypercube (7 levels each, 16,807 flights), with a 15 m/s wind in a random direction. A second analysis varies only the wind, over 1,500 cases.
5. **Supporting analyses.** Standalone scripts cover the CFRP casing (classical lamination theory, netting analysis, buckling), the bending modes, and the aerodynamic coefficients.
 
Structure of the Simulink model:
 
```mermaid
flowchart LR
    EOM["Equations of motion<br/>3-DoF rigid body, launch rail"]
    ENV["Environment<br/>COESA atmosphere, gravity"]
    STG["Staging controller<br/>stage 1, coast, stage 2, coast, capsule"]
    AER["Aerodynamics<br/>body and fins, re-entry, parachute drag"]
    REC["Recovery<br/>drogue and main deployment"]
    EOM --> ENV & STG & AER & REC
    ENV --> EOM & STG & AER & REC
    STG --> EOM & AER
    REC --> AER
    AER --> EOM
```
 
## Results
 
**Nominal flight**
 
| Event | Time | Altitude |
|---|---|---|
| Lift-off | T+0 s | 0 km |
| First-stage burnout and second-stage ignition | T+23 s | 10 km |
| Second-stage burnout | T+49 s | 43 km |
| Capsule separation | T+79 s | 75 km |
| Start of microgravity | T+95 s | 115 km |
| Apogee | T+236 s | 205 km |
| End of microgravity | T+375 s | 115 km |
| Parachute sequence | T+445 s | 12 km |
| Splashdown, about 65 km downrange | T+530 s | 0 km |
 
The capsule stays within both microgravity limits for about 280 s. The acceleration peaks at 5 g at the end of each burn.
 
| Thrust | Total acceleration |
|---|---|
| ![Thrust](microgravity-sounding-rocket/results/thrust.png) | ![Total acceleration](microgravity-sounding-rocket/results/total_acceleration.png) |
 
| Altitude vs downrange | Microgravity quality |
|---|---|
| ![Altitude vs downrange](microgravity-sounding-rocket/results/altitude_vs_downrange.png) | ![Microgravity quality](microgravity-sounding-rocket/results/microgravity_quality.png) |
 
**Monte Carlo analysis**
 
- Across the 16,807 dispersed flights, the apogee ranges from 174 to 247 km, with a mean of 208 km. About 74% of the cases reach 200 km.
- Every capsule landing point lies within 100 km of the pad, well inside the 150 km limit. The mean landing point is 65 km downrange.
- The apogee shortfall in the remaining quarter of the cases is the main open point for the next design phase.
 
| Apogee distribution (16,807 cases) | Landing points under wind (1,500 cases) |
|---|---|
| ![Apogee distribution](microgravity-sounding-rocket/results/monte_carlo_apogee.png) | ![Landing dispersion under wind](microgravity-sounding-rocket/results/monte_carlo_wind_landing.png) |
 
## Repository structure
 
```
microgravity-sounding-rocket/
├── run_nominal_flight.m             nominal flight simulation and plots
├── run_monte_carlo_dispersion.m     Monte Carlo on performance parameters (16,807 runs)
├── run_monte_carlo_wind.m           landing dispersion due to wind (1,500 cases)
├── plot_monte_carlo_dispersion.m    plots from the saved Monte Carlo results
├── run_sizing.m                     subsystem sizing, writes data/*.mat (needs NASA CEA)
├── model/trajectory_sim.slx         Simulink flight model
├── src/                             sizing functions, CEA interface, post-processing
│   └── third_party/                 File Exchange utilities
├── data/                            final design data and Monte Carlo results
├── preliminary_design/              baseline Delta-V, multistage optimisation, sensitivity
├── analyses/                        composite structure, modal analysis, aerodynamics
├── cea/                             place NASA CEA here to re-run the sizing
└── results/                         figures shown in this README
```
 
## How to run
 
The model needs MATLAB and Simulink R2022b or later, with the Aerospace Toolbox and Aerospace Blockset.
 
- **Nominal flight:** run `run_nominal_flight.m`. It loads the final design from `data/`, simulates the flight and plots the results.
- **Wind dispersion:** run `run_monte_carlo_wind.m` (a few minutes).
- **Saved Monte Carlo results:** run `plot_monte_carlo_dispersion.m` to plot them without re-running the simulations.
- **Full Monte Carlo:** run `run_monte_carlo_dispersion.m`. It needs the Statistics and Machine Learning Toolbox, and its 16,807 runs take many hours.
- **Re-sizing:** run `run_sizing.m`. It needs the Optimization Toolbox and NASA CEA, which is not distributed here (see `cea/README.md`, Windows only).
 
The scripts in `preliminary_design/` and `analyses/` are standalone. Depending on the script, they use the Optimization, Curve Fitting or Symbolic Math Toolbox.
 
## Assumptions and limitations
 
- The flight is planar, over a flat and non-rotating Earth. Wind is not modelled during the ascent; it only displaces the capsule and the spent stages during their descent.
- Combustion properties are frozen and constant during each burn.
- In the dispersion analysis, propellant-mass uncertainty is represented through the burn time.
- Masses of nozzles, structure and avionics come from mass estimation relationships. Avionics, at about 125 kg, is the largest inert mass, so it is the first figure to refine.
 
## Notes on this version
 
This repository was assembled from the team's working folders after the project. The changes were:
 
- The entry scripts were renamed, and Windows-only file paths were made portable.
- The CEA executable was moved out of the code.
- The two-stage version of `sizingPRP.m` was missing from the archive, so it was rebuilt from the single-stage version. It reproduces the nozzle masses and centroids stored in `data/` exactly.
- The Simulink model is the R2022b version used for the project; a later experimental 6-DoF edit is not included.
 
The figures come from the team's final presentation and were produced by this code.
 
## Credits
 
- Code and analyses by the laMASA team listed above.
- `src/third_party/ellipse.m`: D. G. Long (Brigham Young University), MATLAB File Exchange, extended by the team with label and line-style arguments.
- `src/third_party/lhsdesign_modified.m`: MATLAB File Exchange.
- Combustion properties: NASA CEA (Chemical Equilibrium with Applications), Glenn Research Center.
