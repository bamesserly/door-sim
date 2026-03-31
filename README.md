# Door Swing Simulation — Lagrangian Mechanics

I have a door that swings closed under gravity. I added shims to the bottom hinge, which solved the problem, but it caused the door to rub against the frame in one spot in the top corner. Why? How?

We'll start with a naive physics sim: rigid body, frictionless; primary
variable: hinge axis angle off plumb. Other factors down the road: plumb door
frame, square door frame, (not)level floor, door mass distribution, simplified
hinge geometry.

Suspect right away that the rigid body assumption is not valid and leads to the rubbing.

![Door swing simulation](door.png)

## Physical Setup
- Rigid door, three hinges, single generalized coordinate **θ** (angle of opening)
- Hinge axis tilted by small angle **φ** from vertical — this is the mechanism that causes closing
- COM at distance **r** from hinge axis
- No friction or air resistance (for now)

## Geometry
COM height as a function of θ:

**z(θ) = r · sin(φ) · (1 - cos(θ))**

- θ = 0: door closed, z = 0
- θ = π/2: z = r·sin(φ)
- θ = π: door fully open, z = 2r·sin(φ) (maximum)

## Lagrangian

**L = ½Iθ̇² − mgr·sin(φ)·(1 − cos(θ))**

Where **I** is the moment of inertia of the door about the hinge axis.

## Equation of Motion

**Iθ̈ = −mgr·sin(φ)·sin(θ)**

This is a simple pendulum equation. Stable equilibrium at θ=0 (closed), unstable at θ=π (fully open). Door swings closed from any initial angle θ₀ with θ̇₀ = 0.

## Parameters to Expose
- `phi` — hinge axis tilt angle (primary control for closing behavior)
- `r` — COM distance from hinge axis
- `I` — moment of inertia (for a uniform rectangular door: I = m·w²/3, w = door width)
- `m` — door mass
- `g` — gravity

## Friction
- Add viscous friction term: **Iθ̈ = −mgr·sin(φ)·sin(θ) − bθ̇**
