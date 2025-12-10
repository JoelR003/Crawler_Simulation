#!/bin/bash
# Nueva posicion = 90º rampa inicial
X=1.1554
Y=-17.4832
Z=8.8239 
ROLL=0.0
PITCH=1.57079632679
YAW=1.57079632679

# Llamar al launch con los valores nuevos
ros2 launch simulation simulation.launch.py \
  x:=${X} \
  y:=${Y} \
  z:=${Z} \
  roll:=${ROLL} \
  pitch:=${PITCH} \
  yaw:=${YAW}
