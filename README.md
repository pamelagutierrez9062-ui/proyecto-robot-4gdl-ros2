# Sistema Autónomo de Clasificación y Apilamiento de Objetos con Manipulador de 4 GDL (ROS 2 Jazzy)

**Universidad de Guadalajara — Centro Universitario de Ciencias Exactas e Ingenierías (CUCEI)**  
**Carrera:** Ingeniería en Mecatrónica Inteligente  
**Materia:** Robótica  

## Descripción del Proyecto
Este repositorio contiene la implementación completa de una celda robótica autónoma simulada en **ROS 2 Jazzy** y **Gazebo**, equipada con un brazo manipulador de 4 grados de libertad (4 GDL) y una cámara cenital estática (`eye-to-hand`).

El sistema detecta **6 cubos** (dos rojos, dos verdes y dos azules), los clasifica mediante visión artificial combinando segmentación en espacio **HSV** y un modelo de aprendizaje automático (**Random Forest**), calcula su cinemática inversa de forma analítica y los organiza mediante una Máquina de Estados Finitos (`FSM`), **apilando verticalmente cada pareja de cubos del mismo color** en tres torres independientes.

---

## Estructura del Workspace

```text
proyecto_robot_4gdl/
├── README.md                  # Instrucciones de instalación y ejecución (RF8)
├── corrida_completa/          # Registro rosbag2 en formato MCAP de una corrida autónoma (RF7)
│   ├── corrida_completa_0.mcap
│   └── metadata.yaml
└── src/
    ├── my_robot_description/  # Modelo URDF/Xacro, mundo celda.sdf y launch principal
    ├── my_robot_vision/       # Nodo de percepción visual (OpenCV + Random Forest + TF2)
    ├── my_robot_task/         # Nodo gestor de tarea (FSM), IK analítica y controllers.yaml
    └── cucei_bot_description/ # Modelo cinemático alternativo de referencia (4 GDL)