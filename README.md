# Proyecto Final: Manipulador Autónomo de 4 GDL en ROS 2 Humble

Sistema autónomo en simulación (Gazebo + ROS 2 Humble) que integra percepción artificial (Visión Clásica HSV e IA con YOLOv8), estimación de pose en TF2, cinemática inversa analítica para 4 GDL y control mediante máquina de estados finitos (FSM) con `ros2_control`.

## Estructura del Workspace
- `mi_robot_description`: Modelo URDF/Xacro del robot de 4 GDL, sensor de cámara virtual, mundo en Gazebo y controladores.
- `mi_robot_vision`: Nodo de detección y clasificación por color (Clásico vs IA) y publicación de transformaciones TF2.
- `mi_robot_task`: Cinemática inversa analítica y Máquina de Estados Finitos (FSM) con recuperación ante fallas.
- `mi_robot_bringup`: Archivo de lanzamiento único para iniciar todo el sistema.

## Compilación y Ejecución
```bash
cd ~/mi_robot_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch mi_robot_bringup sistema_completo.launch.py
