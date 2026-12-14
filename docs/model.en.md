# From the rear axle to the vehicle footprint

**English** · [简体中文](model.md) · [Project home](../README.md)

## Why locate the vehicle at the rear axle?

At low speed with no lateral slip, rear-axle velocity points along the vehicle axis. With signed arc length s, the position derivative is (cos θ, sin θ) and the heading derivative is κ = tan δ / L. A wheelbase of 2.8 m and maximum steering of 30° give a minimum rear-axle turning radius of about 4.85 m. Reverse motion makes s negative, reversing the heading change for the same steering angle.

For constant steering, move in [vehicle.py](../parking/vehicle.py) sets h = κs/2. The displacement is s·sin(h)/h times (cos(θ+h), sin(θ+h)), and the heading increases by 2h. This is the chord of an arc subtending 2h. At zero steering, sin(h)/h tends to one. NumPy's normalized sinc takes h/π. A quarter turn from the origin with initial heading zero should end at (R,R,π/2).

## Why can the rear axle reach the bay center and still fail?

The front and rear ends lie 3.3 m ahead of and 1.0 m behind the rear axle. The body is 1.8 m wide. Its center is 1.15 m ahead of the axle. [scene.py](../parking/scene.py) offsets the target axle 1.15 m backward from the bay center along the desired heading. Maps use degrees and calculations use radians. The bay axis and final heading can differ by 180°.

The is_park test requires every corner to lie in the inward half-plane of every bay edge. Touching a bay line is allowed. Collision detection projects both rectangles onto the two distinct edge normals of each rectangle. Separation on any axis rules out overlap. Otherwise contact counts as collision. The entire footprint must also remain inside the map. The occupied_goal case demonstrates why containment and collision require separate checks.

## How are the original maps checked?

[suite.py](../parking/suite.py) inverts straight and constant-curvature segments from the goal to construct a starting pose, then replays the commands from that pose. The angled bay makes an acute angle of 60° with the aisle. For parallel parking, two opposite-curvature arcs produce lateral displacement 2R(1−cos α). Solving for α gives a 3.5 m offset. The two narrower cases finish by moving forward 1.15 m.

This construction establishes a sampled feasible sequence without claiming minimum gear changes. Steering rate is unmodeled and discrete samples cannot certify continuous clearance.

The geometry pipeline runs from scene JSON through footprint calculations, replay and plotting. The [independent Hybrid A* prototype](../extensions/hybrid.py) searches from scene data alone. Future speed planning will split the path at gear changes, with feedback controlling steering and acceleration and an evaluator checking the executed trajectory.
