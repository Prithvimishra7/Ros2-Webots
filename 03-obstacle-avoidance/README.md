# Go-to-Goal with Obstacle Avoidance (Webots)

An e-puck robot that drives to a goal while steering around boxes, using its 8 infrared
distance sensors and **potential fields**. Position comes from wheel odometry (Project 2).

## How it works

The robot adds two arrows together every step:

- **Goal pull:** an arrow of length 1 pointing at the goal
- **Obstacle push:** each distance sensor pushes the robot away from what it sees,
  and the closer the object, the stronger the push

```
final direction = goal pull + K_PUSH × obstacle push
```

Far from obstacles, the goal pull wins and the robot drives straight. Near a box,
the push wins and it curves around it. It also slows down when something is close.

**Sensor reading → strength (0 to 1):**

```
strength = clamp((value − 80) / (600 − 80), 0, 1)
```

About 80 means nothing is there, 600 or more means very close.

## Tuning

| `K_PUSH` | Behaviour |
|---|---|
| too small (0.5) | reacts too late and scrapes the boxes |
| default (2.5) | smooth weaving to the goal |
| too large (6.0) | overreacts, takes big detours, can't fit through gaps |

`K_PUSH` doesn't change how far the robot can see (about 7 cm), only how hard it reacts.

## The weakness: local minimum

In a U-shaped trap with the goal behind it, the goal pull and the wall push are equal and
opposite. They cancel, so the robot gets stuck inside the U. A purely reactive robot has
no map and no memory, so it can't see that it should go around.

This is fixed in the next project, [Grid map + A* path planning](../04-astar-path-planning/),
which plans the whole route on a map before moving.

## Run it

1. Open `worlds/avoid.wbt` in Webots and press **Play**.
2. Change `K_PUSH`, `GOAL` or the box positions to experiment.

## What I learned

- Turning raw sensor values into a normalised 0-to-1 strength
- Blending two behaviours by adding vectors (potential fields)
- Tuning a gain is a trade-off between safety and smoothness
- Reactive control fails in local minima, which motivates global planning
