# Simulación
0. Dependencias a instalar del ROSbot XL

Para configurar el ROSbot sin necesidad de hacerlo de manera manual se proporciona un script que realiza la tarea.  Para utilizarlo, basta con darle permiso de ejecución y, seguidamente, ejecutarlo:
```bash
chmod +x setup_rosbot.sh
```

```bash
./setup_rosbot.sh
```
1. Compilar paquetes necesarios

Para compilar el proyecto completo por primera vez, es necesario construir todo el workspace, debido a que el rosbot esta compuesto por múltiples paquetes:
```bash
colcon build --symlink-install
```

Una vez compilado por primera vez, no es necesario recompilar todo cada vez que se introduzcan cambios en "Simulación". Basta con compilar con:
```bash
colcon build --symlink-install --packages-select simulation
```
2. Preparar el entorno ROS2

Antes de ejecutar los nodos de ROS2 o lanzar la simulación, hay que "sourcear": 
```bash
source install/setup.bash
```
Esto es importante para que ROS2 encuentre los paquetes recién compilados y se lance sin errores.

3. Lanzar la Simulación

Para iniciar los nodos de ROS, el plugin y la simulación en conjunto, se utiliza el siguiente comando
```bash
ros2 launch simulation simulation.launch.py
```


Tópicos relevantes a tener en cuenta:


rosbot_xl_base_controller/cmd_vel_unstamped  => /cmd_vel  (geometry_msgs/Twist) : Tópico que controla el movimiento del rosbot es rosbot_xl_base_controller/cmd_vel_unstamped pero está, por defecto, redirigido a cmd_vel. En caso de necesitar añadir más rosbot esto se puede cambiar en futuras versiones.

rosbot_xl_base_controller/odom (nav_msgs/Odometry) : Tópico para la odometría, útil para conocer la posición y orientación del rosbot.

/rosbot_xl/adhesion_force (ignition::msgs::Vector3d): Aplicar una fuerza personalizada al robot.

/rosbot_xl/reset_force (ignition::msgs::Boolean): Restablecer la fuerza que se estaba aplicando al inicio.

***Adicional***

Para modificar algunos parámetros del ROSbot, por ejemplo su posición inicial en la simulación, hay que editar el archivo launch y cambiar los valores definidos en "launch_arguments".

No obstante, para facilitar la ejecución de pruebas en distintas posiciones iniciales sin cambiar manualmente el launch se incluyen scripts que lo automatizan. Un ejemplo de uso es el siguiente donde es suficiente con darle permiso de ejecución y, seguidamente, ejecutarlo:
```bash
chmod +x spawn<angulo>.sh
```

```bash
./spawn<angulo>.sh
```