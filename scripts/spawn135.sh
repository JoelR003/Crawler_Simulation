#!/bin/bash
# Nueva posicion = 135º rampa 
X=1.2762
Y=-17.0575 
Z=9.6698
ROLL=3.0905
PITCH=-0.9666
YAW=1.5786

# Llamar al launch con los valores nuevos
ros2 launch simulation simulation.launch.py \
  x:=${X} \
  y:=${Y} \
  z:=${Z} \
  roll:=${ROLL} \
  pitch:=${PITCH} \
  yaw:=${YAW}
