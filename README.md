# Clasificación autónoma con el CUCEI-BOT V2
Proyecto final de Programación de Robots, Paulo Fabián Ruiz Castillo. El modelo retoma los cuatro ejes y las dimensiones de la Actividad 4. ROS 2 Humble, Ubuntu 22.04 y Gazebo Fortress. Se necesita una sesión gráfica con OpenGL para Gazebo, RViz y el grafo.

## Instalación
Con ROS 2 Humble Desktop y su repositorio apt ya configurados, descomprime el proyecto en una carpeta cuya ruta no tenga espacios. Desde el directorio que contiene este README:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep python3-scipy python3-numpy libignition-gazebo6-dev ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2-controllers ros-humble-xacro ros-humble-cv-bridge ros-humble-rqt-graph xdotool imagemagick
# Solo si rosdep todavía no se ha inicializado en esta computadora:
# sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y --skip-keys ignition-gazebo6
colcon build --symlink-install
source install/setup.bash
```

## Demostración con un launch
```bash
ros2 launch cucei_bringup celda.launch.py cantidad:=6 semilla:=42 metodo:=ia velocidad:=0.85
```
Elige de 3 a 6 piezas. La semilla determina ubicación y clase. Cambia el método a `clasico` para utilizar el canal dominante. Observa el estado en RViz y el conteo final en `evidencia/resultado.json`. Cierra la demostración con Ctrl+C antes de iniciar otra.

## Corrida con evidencia
```bash
bash pruebas/corrida.sh 6 42
# Usa la carpeta que imprime el comando
python3 pruebas/evaluar_bag.py evidencia/NOMBRE_DE_CORRIDA
ros2 bag info evidencia/NOMBRE_DE_CORRIDA/bag
```
El script abre rqt_graph y captura su ventana en X11. En Wayland, guarda manualmente el grafo desde rqt_graph mientras la celda está activa. Revisa que aparezcan gestor, percepción y controlador. El rosbag contiene imágenes sin comprimir y puede ocupar varios GB. Para la entrega conserva la carpeta de una corrida con `completa: true`, bag íntegro, grafo legible, métricas y SDF inicial. Repite con semillas diferentes para estimar variabilidad. Para inspección: `ros2 control list_controllers`, `ros2 topic hz /camara/imagen`, `ros2 topic echo /camara/info --once`, `ros2 run tf2_ros tf2_echo base_link camara_optica`. Si falta CameraInfo, consulta `ign topic -l` y ajusta el tópico del puente en celda.launch.py al publicado por tu versión de Fortress.

## Pruebas reproducibles sin ROS
```bash
python3 pruebas/validar.py
```
Requiere NumPy y SciPy. El resultado conservado en pruebas/resultados.json se obtuvo ejecutando el script. Las escenas de diagnóstico son imágenes sintéticas independientes de Gazebo. Para comparar con imágenes del propio simulador utiliza evaluar_bag.py. La métrica de llegada del JSON es el error XY observado por cámara hasta la marca. El evaluador del bag obtiene por separado el error de localización inicial contra la geometría del mundo.

## Estructura
- cucei_description contiene el Xacro original adaptado, el mundo, la configuración de control y el sistema de unión física.
- cucei_vision localiza los objetos en base_link. El tópico /piezas lleva por objeto la clase y las coordenadas XYZ en metros. /poses lleva marcadores con marco y sello de tiempo.
- cucei_task resuelve la cinemática, valida la trayectoria y coordina la recuperación.
- cucei_bringup genera la distribución y arranca los procesos con un único launch.
- El paquete V2 contiene el código actualizado y los ensayos numéricos; no incluye el informe ni el historial V1 para evitar confundir versiones. Conserva el ZIP anterior por separado.

## Cambios y validación V2
- Modelo propio de cuatro ejes y dimensiones V1 conservados; se agregó una pinza paralela visible con dos dedos accionados por ROS 2. La retención de piezas sigue usando una unión fija simulada, no contacto por fricción.
- Corrección de registro del plugin C++: alias `sim` en lugar de `gz`, interfaces de sistema explícitas, tipo de unión explícito y C++17. Ver documentación de Fortress: https://gazebosim.org/api/gazebo/6/createsystemplugins.html . La V2.1 compiló en Ubuntu según el reporte de Claudio; la V2.2 requiere una nueva corrida de aceptación.
- Selección del siguiente objeto por costo de ciclo completo; dos ramas IK evaluadas dentro de límites; posiciones de inspección laterales fuera de la zona de trabajo.
- Perfiles cúbicos con velocidades explícitas, límite de aceleración de planificación y velocidad configurable (0.1 a 1.0). Se conserva la comprobación geométrica aproximada de la mesa, no es detección exhaustiva de colisiones.
- Observaciones consistentes en tres imágenes, mediana de posición y verificación de destino y origen; parada si el estado de la acción o del acople es incierto.
- El resultado informa tiempo simulado por pieza, tiempo de pared y tiempo planificado.

```bash
python3 pruebas/validar.py
python3 pruebas/comparar_v1_v2.py
```
30 escenas reproducibles, 180 piezas y 1260 tramos V2: V1 46.57 s vs V2 44.83 s de trayectoria por escena, reducción de 3.74% (V2.2, con poses de inspección laterales). Excluye arranque, visión, acople y dinámica. No compara con Silver en ejecución real. El test sintético de visión tiene 90/90 aciertos con luz normal y objetos de diferente color superpuestos, pero 21/90 en penumbra: no es una solución universal de visión.

### Diagnóstico de compilación
En una carpeta V2 independiente (no sobreescribir V1):
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
ros2 launch cucei_bringup celda.launch.py cantidad:=3 semilla:=42 velocidad:=0.85
```
Si falla el plugin, conservar el primer error (no solo las últimas líneas) de `log/latest_build/cucei_description/stderr.log`. Si el launch no avanza, comprobar controladores, cámara y acople con `ros2 control list_controllers`, `ros2 topic hz /piezas`, `ign topic -l` y `ros2 topic echo /acople/estado`. No se ejecutó ROS 2 ni Gazebo en el entorno de edición; no afirmar una corrida exitosa hasta comprobar `evidencia/resultado.json`.

### Comparación real con Silver
Usar la misma computadora, misma cantidad de objetos, mismo punto inicial y condiciones equivalentes, 5 corridas o más por sistema. Registrar piezas correctas / total, tiempo desde la primera detección hasta la última verificación y segundos por pieza correcta. Informar que Silver usa dos dedos con sensores de contacto y V2 usa acople fijo simulado: no son pruebas equivalentes de calidad de agarre físico.

## Corrección de garra V2
Se añadió palma y dos dedos prismáticos, con controlador `/garra/follow_joint_trajectory`. El gestor abre al iniciar y mueve los dedos antes de enviar la orden de acople. Se conservan los cuatro ejes, el TCP de 0.16 m y la planificación original. Los dedos son visuales y tienen masa, pero no colisiones: no se afirma agarre físico por contacto.

Para probar manualmente con el gestor detenido, y los controladores activos:
```bash
ros2 control list_controllers
ros2 action send_goal /garra/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [garra_izquierda, garra_derecha], points: [{positions: [0.012, 0.012], time_from_start: {sec: 1}}]}}"
```
Usa `[0.0, 0.0]` para cerrar. Se requiere verificar en Gazebo y RViz en Ubuntu; las pruebas estáticas no sustituyen la compilación ni la corrida física simulada.


## Revisión V2.1: diagnóstico de Claudio y correcciones de agarre
Base: CUCEI_BOT_V2_GARRA_CORREGIDA.tar.gz. Según la prueba reportada por Claudio, los cuatro paquetes anteriores compilan en Humble/Fortress y el brazo llega a TOMAR. Esta revisión conserva el modelo, visión y planificador.
- Inicio: consulta list_controllers hasta confirmar los tres estados active; además reintenta hasta 30 veces la apertura si el controlador rechaza la acción. No reenvía una orden cuyo estado es incierto.
- Garra: límites mecánicos ampliados a -0.003 y 0.015 m; consignas de 0 y 0.012 m e inicial de 0.012 m, ahora interiores al rango. Duración 1.2 s; tolerancia de trayectoria desactivada, tolerancia final 0.002 m conservada y goal_time 4 s. Se registran posiciones de dedos y códigos de error.
- Acople: el plugin conserva la identidad de la pieza unida; después de levantar y después de trasladar, verifica que la pieza esté a más de 0.38 m del piso y a menos de 0.055 m del TCP. No continúa si falla esa comprobación. La unión sigue siendo simulada, no un agarre por fricción.
- Verificación: dos observaciones consecutivas del destino y origen; hasta ocho intentos. El script de corrida admite CUCEI_TIMEOUT_S (900 por defecto) y devuelve un código distinto de cero si la clasificación queda incompleta.

### Prueba de aceptación en Ubuntu 22.04/Humble/Fortress
Usar un workspace nuevo, sin overlays de versiones anteriores. En la carpeta del README:
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
ros2 launch cucei_bringup celda.launch.py cantidad:=6 semilla:=42 velocidad:=0.85
```
Comprobar que aparecen `Garra abrir`, HOME, DETECTAR, APROXIMAR, TOMAR, `Garra cerrar`, `Acople cerrar: confirmado`, TRANSPORTAR, dos confirmaciones de `Acople verificar`, SOLTAR y VERIFICAR por pieza. El criterio final es `completa: true`, `confirmadas: 6`, `esperadas: 6` en evidencia/resultado.json. Cerrar Gazebo antes de repetir con otra semilla o con `bash pruebas/corrida.sh 6 42`.
Si se detiene, conservar la salida de `/joint_states`, los errores del gestor y `ros2 control list_controllers`. La ampliación de límites es una hipótesis de corrección física aún no probada en Fortress; no se garantiza que resuelva el bloqueo. En este entorno solo se ejecutaron las pruebas independientes de ROS, revisión estática y validación del empaquetado; no se compiló el plugin modificado ni se ejecutó Gazebo.


## Revisión V2.2: continuidad después de SOLTAR
Claudio reportó que V2.1 compila y completa el primer depósito en Ubuntu 22.04 / Humble / Fortress (3 piezas, semilla 42, IA, velocidad 0.85), pero el gestor falla antes de subir con `muñeca no neutra`. El planificador exigía 0.00001 rad y el controlador admite 0.025 rad. La perturbación tras desacoplar es una hipótesis compatible con el reporte, no una medición reproducida aquí.

- `plan.py`: tolerancia de muñeca de ±0.025 rad, coherente con control.yaml. FK y comprobación aproximada de mesa consideran la rotación real de joint_4; no se sustituye la medición por cero. Todas las metas de IK conservan muñeca neutra.
- `tarea.py`: espera muestras articulares nuevas y estables antes de planificar; después de abrir/desacoplar espera al menos 0.3 s de estabilidad en tiempo de pared (hasta 8 s). Si la desviación persiste, informa un fallo en vez de enviar una trayectoria inválida. Se conserva la secuencia de garra/acople comprobada en V2.1.
- La cámara confirma la desaparición de la pieza del origen, el conteo de entrada y su posición de destino. Se exigen dos verificaciones consecutivas y se pueden usar dos poses laterales, con diez intentos por pose. No se da por válida una pieza solo porque el acople se abrió. Al terminar se publica FIN o FALLO según corresponda.
- Se priorizan poses laterales para reducir oclusiones (no verificadas todavía en Gazebo). El tiempo planificado promedio de seis piezas es 44.83 s; no incluye las esperas ni el tiempo real de simulación. No se modifican el plugin C++, el URDF ni control.yaml respecto a V2.1.

### Ensayos reproducibles sin ROS
```bash
python3 pruebas/validar.py
python3 pruebas/comparar_v1_v2.py
python3 pruebas/regresion_v22.py
```
840 tramos nominales, 48 retiros con desviaciones hasta ±0.025 rad, rechazo de desviaciones superiores y 270 ciclos de planificación/observación sintética en 60 escenas de 3 y 6 piezas. Los JSON adjuntos son resultados de estas pruebas, no evidencias de Gazebo.

### Aceptación pendiente en Gazebo
Descomprimir en un workspace nuevo. Compilar, cargar el overlay y ejecutar primero:
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
ros2 launch cucei_bringup celda.launch.py cantidad:=3 semilla:=42 metodo:=ia velocidad:=0.85
```
Comprobar `Liberación estable`, `VERIFICAR`, `Depósito` y el inicio de otro `DETECTAR` hasta `FIN`. En evidencia/resultado.json exigir completa=true y confirmadas=3. Cerrar el launch antes de la segunda corrida con `cantidad:=6` y exigir confirmadas=6. Finalmente ejecutar `bash pruebas/corrida.sh 6 42` para obtener bag, launch.log y resultado.json. No hay ROS/Gazebo instalado en el entorno de edición; la integración completa queda pendiente de Claudio.
