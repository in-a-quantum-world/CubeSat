# Controls

One-axis model, controller and tuning for the cube balancing on its stand.

## Design values

| Quantity | Value |
|---|---|
| Mass (cube and stand) | 0.794 kg |
| Pivot to centre of mass Length | 152.8 mm |
| Inertia about the pivot | 0.0206 kg m^2 |
| Wheel inertia, I_w | 5.0e-5 kg m^2 |
| MgL | 1.19 N m/rad |
| Unstable pole | 7.6 1/s (tilt doubles every 91 ms) |
| Motor | GM2804, Kv 168 rpm/V, 9 ohm, 1.5 A limit, 3S pack (9.0 to 12.6 V) |
| Stall torque at 11.1 V | 0.070 N m |

The control loop runs at 200Hz, and we have added a 15ms lag to account for measurement time from the IMU.

The winding resistance still has to be measured: the motor spin test notes
about 5.6 ohm and our model uses 9 ohm.

## Controller

    tau = Kp*(theta - b) + Kd*theta_dot + Kw*w_wheel
    b_dot = -kb*w_wheel

`b` is the balance point. It moves until the wheel stops speeding up, so a
centre-of-mass offset does not need an integral term.

## Gains

We created a cost function which is a weighted sum of four test results, namely chirp, recovery, offset and power which are each divided by the
hand tuned result on the nominal cube and then averaged over 16 randomised cube specs. 
Here are the results of the obtained controller parameters using this approach:

| Method | Simulations | Cost | Kp | Kd | Kw | kb |
|---|---|---|---|---|---|---|
| Hand-tuned (wn 15 rad/s, zeta 0.8) | | 1.46 | 5.83 | 0.494 | 5.0e-4 | 3.0e-5 |
| Random search, typical run | 80 | 1.01 | 3.93 | 1.05 | 3.2e-4 | 1.4e-4 |
| Grid search | 11,664 | 0.80 | 4.17 | 0.731 | 2.3e-4 | 4.9e-5 |
| Bayesian optimisation | 80 | 0.78 | 4.00 | 0.864 | 3.2e-4 | 6.8e-5 |

Kp is in N m/rad, Kd and Kw in N m s/rad. The Bayesian gains are the ones in
`current/firmware/svarog_controller.h`.

## Monte Carlo across 2,000 randomised cubes

| Result | Hand-tuned | Tuned |
|---|---|---|
| Fell when released from 1 deg | 3.7 % | 2.8 % |
| Fell after an 8 deg/s knock | 5.2 % | 5.0 % |
| Fell while holding for 20 s | 0 | 0 |
| RMS tilt in the chirp test, median | 0.113 deg | 0.069 deg |
| Power while holding, median | 0.18 W | 0.09 W |

The falls happen at low battery voltage. With the tuned gains no cube fell
above 11.4 V.

## Folders outline

| Folder | Contents |
|---|---|
| `current/matlab` | Model and analysis scripts |
| `current/tuning` | Python simulation, the three searches and the Monte Carlo |
| `current/results` | Tables and figures: `grid_search`, `bayesian_optimisation`, `random_search`, `monte_carlo` |
| `current/firmware` | `svarog_controller.h` the controller with the tuned gains |
| `outdated` | The MATLAB and Simulink model from earlier, no longer in use |

## Reproducing the results

    cd controls/current/tuning
    pip install -r requirements.txt
    python run_tune3c.py        # searches and Monte Carlo, about 15 minutes
    python fig_tune3.py         # tune3_summary.png
    python export_results.py    # tables and figures in ../results, about 5 minutes

The searches use fixed seeds, so the numbers come out the same on every run.
