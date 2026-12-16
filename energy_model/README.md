# Dyulon Mission Energy Model

The Dyulon Mission Energy Model estimates the battery capacity, in watt hours (Wh), that the Dyulon VTOL drone needs to complete one medical delivery mission. A mission is defined as a 100 km outbound flight with a 10 kg payload, a vertical landing, a 100 km return flight without the payload, and a second vertical landing. The model sums the energy for cruise and for the vertical takeoff and landing phases, then applies a safety reserve and battery losses.

A Monte Carlo simulation reruns the model 5,000 times with uncertain inputs sampled at random. It reports how often each candidate battery pack would provide enough energy, and a one at a time sensitivity analysis shows which input has the largest effect on the result.

**Status:** Preliminary (version 1.0). Several inputs are unvalidated placeholders (see [Inputs and assumptions](#inputs-and-assumptions)). Results must not be used for design decisions until the inputs are confirmed.

## Contents

* [Files](#files)
* [Prerequisites](#prerequisites)
* [Usage](#usage)
* [Expected output](#expected-output)
* [Method](#method)
* [Inputs and assumptions](#inputs-and-assumptions)
* [Results](#results)
* [Known limitations](#known-limitations)
* [Troubleshooting](#troubleshooting)
* [Changelog](#changelog)
* [Additional resources](#additional-resources)
* [Maintainer](#maintainer)
* [Licence](#licence)

## Files

| File | Description |
|---|---|
| `energy_model.py` | Energy model functions, Monte Carlo simulation and sensitivity analysis |
| `README.md` | This document |

## Prerequisites

* Python 3. The script uses only the standard library (`math` and `random`), so no packages need to be installed.

## Usage

1. Open a terminal in the `energy_model` folder.
2. Run the script:

   ```
   python energy_model.py
   ```

3. Compare the final lines of the output with [Expected output](#expected-output).

The random number generator is seeded (`random.seed(42)`), so every run produces identical results. The simulation blocks share one random number sequence. Removing or adding code that draws random numbers above a block changes that block's results, even if the block itself is unchanged.

## Expected output

The script prints intermediate test values followed by the simulation results. The final lines of a correct run are:

```
9.1
94.6
base 3345
L/D 2646 4917
takeoff 3012 3686
efficiency 3136 3584
```

| Output | Meaning |
|---|---|
| `9.1` | Percentage of 5,000 runs in which the 2,665 Wh pack is sufficient |
| `94.6` | Percentage of 5,000 runs in which the 4,700 Wh pack is sufficient |
| `base 3345` | Battery required (Wh) with all inputs at the middle of their ranges |
| Last three lines | Battery required (Wh) at the best and worst value of each input |

## Method

```
battery required (Wh) =
  ( weight / L/D x distance                 cruise energy, one way
  + 2 x vertical power x vertical time )    one takeoff and one landing
  x (1 + 25/35)                             return leg at 25 kg instead of 35 kg
  x (1 + reserve)                           safety reserve
  / 3600                                    joules to watt hours
  / (depth of discharge x efficiency)       share of stored energy delivered to the propellers
```

Vertical power is the rotor power required to support and accelerate the drone, calculated with momentum theory, plus the power required to raise its weight at the climb speed. Landing is modelled with the same power as takeoff, because a controlled descent requires thrust close to hover thrust.

**Base case:** L/D 15, 20 s takeoff, 80% efficiency. Result: 2,509.48 Wh. This matches the team's original spreadsheet model. Vertical power in the base case is 13,041 W.

## Inputs and assumptions

| Input | Value or range | Source | Status |
|---|---|---|---|
| Lift to drag ratio (L/D) | 8 to 18 | Engineering team estimate, December 2026 | Not validated; no wind tunnel or CFD data yet |
| Takeoff and landing time | 20 to 50 s each | 20 s from the original spreadsheet model; 50 s equals a 100 m climb at 2 m/s | Analyst assumption |
| Efficiency, battery to propeller | 70% to 80% | Range around the original spreadsheet value of 80% | Analyst assumption |
| Rotors | 4 rotors, 0.1 m radius each | Original spreadsheet model | Placeholder; to be replaced with the selected propellers |
| Mass | 35 kg outbound, 25 kg return | Dyulon Final Report | Fixed; does not vary with battery size |
| Safety reserve | 20% | Original spreadsheet model | Team value |
| Depth of discharge | 80% | Original spreadsheet model | Team value |
| Climb height | 100 m | Original spreadsheet model | Team value |

## Results

Monte Carlo simulation, 5,000 runs, seed 42. L/D, takeoff time and efficiency are each sampled uniformly from the ranges above.

| Battery pack | Runs in which the pack is sufficient |
|---|---|
| 2,665 Wh (13 kg at 205 Wh/kg) | 9.1% |
| 4,700 Wh (Dyulon Final Report) | 94.6% |

These percentages describe uncertainty in the inputs. They are not predicted failure rates for real flights.

Sensitivity analysis: two inputs held at the middle of their range, the third moved from its best to its worst value.

| Input | Battery required, best to worst | Spread |
|---|---|---|
| L/D (18 to 8) | 2,646 to 4,917 Wh | 2,271 Wh |
| Takeoff time (20 to 50 s) | 3,012 to 3,686 Wh | 674 Wh |
| Efficiency (80% to 70%) | 3,136 to 3,584 Wh | 448 Wh |

Within these ranges, L/D has the largest effect. The ranking depends on the chosen ranges, which are not yet supported by test data.

## Known limitations

* Wind, altitude, temperature and the transition between vertical and forward flight are not modelled.
* Mass is fixed at 35 kg and does not change with battery size.
* Hover power uses placeholder rotor dimensions.
* Climb speed and takeoff time are inconsistent. The lifting term uses a fixed climb speed of 2 m/s (a 100 m climb in 50 s), while the acceleration term assumes the 100 m climb takes the selected takeoff time (5 m/s on average at 20 s). The lifting term is about 687 W of 13,041 W in the base case, so the effect is expected to be small, but it has not been measured. Planned correction for version 1.1: set climb speed to climb height divided by takeoff time, and report the change in battery size.
* The return leg is scaled by mass (25/35) instead of being recalculated.
* The model does not check whether the battery can supply the current required in hover.
* The one at a time sensitivity analysis does not capture interactions between inputs.

## Troubleshooting

| Problem | Solution |
|---|---|
| `python: command not found` | Run `python3 energy_model.py` instead. |
| Final lines differ from [Expected output](#expected-output) | Confirm that `random.seed(42)` is present and that no lines drawing random numbers were added or removed above the simulation blocks. |

## Changelog

| Version | Date | Changes |
|---|---|---|
| 1.0 | 2026-12-13 | Initial release: energy model, Monte Carlo simulation with three uncertain inputs (L/D, takeoff time, efficiency), fixed random seed, sensitivity analysis and README. |

## Additional resources

* Dyulon Energy Model spreadsheet: full input list with sources and status. Available to team members on request from the maintainer.

## Maintainer

Alis Uzunoğlu, Quantitative Research Analyst, Dyulon Systems. To report an error or suggest a change, open an issue in this repository.

## Licence

No licence has been specified. All rights reserved by Dyulon Systems until a licence is added.
