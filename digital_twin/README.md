# OctoBouncer digital twin (MuJoCo)

## run
    pip install mujoco numpy
    python sim.py                    # 3D viewer, ball balanced at centre
    python sim.py --pattern circle   # or square
    python sim.py --headless 10      # no viewer, writes log.csv

viewer: double-click the ball, ctrl + right-drag to push it.

## files
- octobouncer.xml - the model (4 crank/coupler/link legs closed onto a free plate, steppers as position actuators, ping-pong ball, `picam` camera under the plate)
- meshes/ - STLs generated from the STEP assembly
- sim.py - emulated Pi camera (fps, latency, noise), Teensy PID + linear IK, stepper speed/accel/microstep limits
- build_model.py + holes.py - regenerate everything from a new STEP export:
      python holes.py your_assembly.stp && python build_model.py   (needs: pip install cadquery-ocp trimesh fast_simplification)

## placeholders to replace with real data
- part masses: PLA density assumed (plate 315 g, crank 27 g, coupler 15 g, link 8 g) -> CONFIG in build_model.py
- stepper torque/speed/accel, microstepping -> sim.py top + CONFIG
- camera fps/latency/noise -> sim.py top
- ball restitution/friction (solref, friction on the ball geom)
- controller: Controller class in sim.py - swap in your Teensy PID and IK

## simplified model
    python sim.py --model octobouncer_simple.xml
same arms, links, plate and ball (full detail, same positions). base board and motors are plain boxes, motor mounts are low-poly, electronics/psu/drivers/pi are removed.
regenerate with: python build_model.py --simple
