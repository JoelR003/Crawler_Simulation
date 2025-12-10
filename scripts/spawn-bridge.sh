#!/bin/bash
# Nueva posicion = 135º rampa 
X=1.3547
Y=-0.0090
Z=5.7348
ROLL=0.2739
PITCH=0.0189
YAW=-0.1441

# Llamar al launch con los valores nuevos
ros2 launch simulation simulation.launch.py \
  x:=${X} \
  y:=${Y} \
  z:=${Z} \
  roll:=${ROLL} \
  pitch:=${PITCH} \
  yaw:=${YAW}
