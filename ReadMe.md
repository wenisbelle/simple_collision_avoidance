# Avoid Collision

This is a very simple collision avoidance test. It is not a finished solution and must be improved, but for now it works as a helper/baseline for the following tests.

## Requirements

- Docker
- NVIDIA Container Toolkit

## Build the image

```
docker build -t collision_avoidance .
```

## Run

```
docker-compose up
```

This launches 7 test scenarios in sequence:

1. **Scenario 0** — Two drones flying head-on toward each other on the same line.
2. **Scenario 1** — Two drones approaching each other on perpendicular paths.
3. **Scenario 2** — Two drones flying parallel paths.
4. **Scenario 3** — Three drones on the same line: a trailing drone, a lead drone, and an opposite drone approaching from the other side.
5. **Scenario 4** — Same as scenario 3, but the drones are added in a different order (trailing, opposite, lead).
6. **Scenario 5** — Same as scenario 3, but the drones are added in a different order (opposite, trailing, lead).
7. **Scenario 6** — Three drones flying in a triangular formation.
