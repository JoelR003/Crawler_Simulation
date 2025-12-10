#!/bin/bash
# Nueva posicion = 0º plano
X=-0.3757
Y=-3.7652
Z=0.00 
ROLL=0.0
PITCH=0.0
YAW=1.57079632679

# Llamar al launch con los valores nuevos
ros2 launch simulation simulation.launch.py \
  x:=${X} \
  y:=${Y} \
  z:=${Z} \
  roll:=${ROLL} \
  pitch:=${PITCH} \
  yaw:=${YAW}
