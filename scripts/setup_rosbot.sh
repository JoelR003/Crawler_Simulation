#!/bin/bash

echo "===> Instalando herramientas ROS..."
sudo apt update
sudo apt install -y ros-dev-tools

echo "===> Importando repositorios rosbot_xl..."
vcs import src < src/rosbot_xl/rosbot_xl_hardware.repos
vcs import src < src/rosbot_xl/rosbot_xl_simulation.repos

echo "===> Inicializando rosdep..."
if ! [ -e "/etc/ros/rosdep/sources.list.d/20-default.list" ]; then
  sudo rosdep init
fi
rosdep update --rosdistro $ROS_DISTRO
rosdep install -i --from-path src --rosdistro $ROS_DISTRO -y

echo "===> Compilando workspace..."
export HUSARION_ROS_BUILD=simulation
source /opt/ros/humble/setup.bash

echo "===> Configurando entorno..."
grep -qxF 'source ~/rosbot_ws/install/setup.bash' ~/.bashrc || \
  echo 'source ~/rosbot_ws/install/setup.bash' >> ~/.bashrc

echo "===> Setup completado. Reinicia la terminal o ejecuta: source ~/.bashrc"
