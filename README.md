# Differential games · Trajectory optimization in Julia

How does one vehicle's planned motion change when another driver is also choosing a trajectory? This project studies a two-car intersection and a robot navigating among two pedestrians.

![Two vehicles approaching an intersection](simulation/results/robot_human1_animation.gif)

[Technical report](report/report.pdf) · [Slides](presentation/presentation.pdf) · [All trajectories](simulation/results/)

## Models and experiments

The project defines the player dynamics, costs, controls and initial conditions in Julia. The numerical solver comes from **iLQGames.jl**. Each script calls `iLQSolver` and checks convergence before rendering results.

| Scenario | Model | Output |
|---|---|---|
| [Intersection](simulation/two-player-intersection.jl) | Two bicycle models with different wheelbases. Costs account for proximity, lane boundaries, speed and effort. | [Trajectory](simulation/results/intersection.png) |
| [Robot and pedestrians](simulation/human_robot1.jl) | Three agents with separate controls and coupled objectives. | [Animation](simulation/results/robot_human1_animation.gif) |
| [Disturbed motion](simulation/human_robot2.jl) | The same cost functions with three seeded acceleration disturbances. | [Animation](simulation/results/robot_human2_animation.gif) |

## Run from the repository root

Install Julia and run each scenario in a fresh process. The scripts use relative output paths and can overwrite the saved figures.

```bash
cd simulation
julia --project=. -e 'using Pkg; Pkg.instantiate()'
julia --project=. two-player-intersection.jl
julia --project=. human_robot1.jl
julia --project=. human_robot2.jl
```

[Project.toml](simulation/Project.toml) lists the dependencies. Package versions may vary without a committed manifest.

## Interpreting the plots

Compare the two pedestrian scenarios to see how changes to the dynamics affect the planned paths. The disturbance generator uses seed 12345. Proximity is penalized in the objective, so solver convergence alone does not certify collision-free motion or global optimality.
