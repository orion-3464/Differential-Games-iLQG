# Differential Games using iLQG

[![Language: Julia](https://img.shields.io/badge/Language-Julia-9558B2.svg)](https://julialang.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

## Overview

This repository contains the source code, technical report, and presentation materials for a project exploring Differential Games through the lens of the Iterative Linear Quadratic Gaussian (iLQG) optimal control algorithm. 

The project focuses on extending single-agent trajectory optimization techniques to multi-agent scenarios, modeling continuous-time dynamic interactions where multiple actors possess coupled, often competing, objectives. All simulations and numerical computations are implemented in Julia to leverage its performance and mathematical syntax in scientific computing.

## Theoretical Framework

*   **Differential Games:** A mathematical framework extending optimal control theory to multi-agent systems. It is utilized to model the interactions of independent actors within a shared dynamical system, with applications in autonomous navigation, economics, and aerospace engineering.
*   **iLQG Algorithm:** A robust trajectory optimization method for solving non-linear control problems. By iteratively constructing local linear-quadratic approximations of the system dynamics and cost functions, iLQG can be adapted to efficiently compute local Nash equilibria in multi-agent environments.

## Repository Structure

```text
Differential-Games-iLQG/
├── presentation/    # Presentation slides summarizing the methodology and findings
├── report/          # Comprehensive technical report detailing the mathematical formulations
├── simulation/      # Julia source code for the iLQG algorithm and system environments
├── .gitignore       # Standard version control ignore rules
└── README.md        # Project documentation
