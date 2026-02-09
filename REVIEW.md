# Project Review: Linear MPC with Quadratic Programming

## Overview

MATLAB implementation of Linear Model Predictive Control (MPC) using quadratic programming (QP) for a MIMO (3-input, 2-output) discrete-time system with a Luenberger observer for state estimation. ~130 lines across 5 MATLAB files.

## Architecture

The control architecture is sound:
1. Continuous-time system discretized via ZOH
2. System augmented with integrating states for offset-free tracking
3. Luenberger observer estimates states from plant output
4. QP solved at each step over prediction horizon (h=10)
5. Receding horizon: only first control move applied

## Bugs and Issues

### Bug 1: Variable Shadowing of `A` (`Untitled2.m:63`)
```matlab
A = [];  % Overwrites system matrix A from line 2
```
The continuous-time system matrix `A` (line 2) is overwritten by the empty inequality constraint matrix. Doesn't break execution (discretized version in `sys.a`), but is a latent error source.

### Bug 2: `umpc` Initialized as Matrix (`Untitled2.m:72`)
```matlab
umpc = zeros(size(H,1));  % Creates NxN matrix, should be Nx1 vector
```
Should be `zeros(size(H,1), 1)`. Wastes memory and warm-start is incorrect.

### Bug 3: Legend/Plot Mismatch (`Untitled2.m:85-87`)
Observer output plot is commented out but legend still has 3 entries for 2 data series.

### Bug 4: Missing Semicolon (`Untitled2.m:46`)
```matlab
ysp = sys.c*xsp    % Prints to console during execution
```

### Bug 5: Constraint Bounds Formulation (`Untitled2.m:54-55`)
```matlab
lb = [lb;sys.lb_u-sys.ub_u; ...];  % e.g., -100 - 150 = -250
ub = [ub;sys.ub_u-sys.lb_u; ...];  % e.g., 150 - (-100) = 250
```
Bounds on delta-u use full range (lb_u - ub_u), which may be overly permissive.

## Code Quality Issues

- **File naming**: Main file is `Untitled2.m` (MATLAB default name)
- **No comments/documentation**: QP decision variable ordering is non-obvious
- **Dense formatting**: Multiple assignments per line reduce readability
- **Hardcoded parameters**: No configuration separation from logic
- **Growing arrays in loops**: Lines 48-60 use concatenation instead of preallocation

## Numerical / Control Design Concerns

- **Semi-definite Hessian**: Q_x=0, R_u=0, R_du=0 makes H positive semi-definite, leading to non-unique solutions. Small regularization (e.g., R_du=0.001) would help.
- **Observer/augmented system**: Observer designed for original system, MPC uses augmented system. Valid but undocumented.
- **Zero D matrix**: Feedthrough `D=zeros(2,3)` never contributes; unnecessary computation.

## Missing Features

- No README or usage instructions
- No tests or validation
- No soft constraints / slack variables for feasibility
- No terminal cost/constraint for stability guarantees
- No input rate constraints despite formulation supporting them

## Summary

| Category | Rating | Notes |
|----------|--------|-------|
| Correctness | Fair | Core loop works; several bugs |
| Code Quality | Poor | No names, no comments, dense formatting |
| Architecture | Good | Clean separation of concerns |
| Numerical Robustness | Fair | Semi-definite Hessian, no feasibility safeguards |
| Documentation | Poor | No README, no inline comments |
| Usability | Poor | Hard to modify or adapt |

The project demonstrates correct MPC fundamentals but reads as a prototype. The listed bugs should be fixed, and the code needs documentation and parameter separation.
