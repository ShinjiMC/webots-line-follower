# Seguimiento de Línea con PID en Webots

Este proyecto consiste en la simulación de un **robot con ruedas (Wheeled Robot)** en el entorno **Webots**, capaz de **seguir una línea negra** utilizando **sensores infrarrojos** y un **controlador PID** implementado en **C++**. El objetivo es que el robot mantenga su trayectoria sobre la línea incluso en curvas cerradas, ajustando su velocidad y dirección de forma autónoma.

![alt text](.docs/image.png)

## Tecnologías Usadas

- [Webots R2020b revision 1](https://cyberbotics.com/#download)
- C++ (API oficial de Webots)
- Control PID
- Sensores infrarrojos de distancia

---

## Algoritmo de Control PID (C++)

El siguiente código implementa el controlador PID para un robot con cuatro ruedas en Webots. Se estructura en funciones modulares para facilitar su comprensión, mantenimiento y ajuste.

### 1. Configuración del controlador PID

Se declaran las variables globales del PID: los parámetros de ajuste y el historial de error.

- `kp`, `ki` y `kd` son las **constantes de ganancia proporcional, integral y derivativa**.
- `last_error` guarda el error anterior para calcular la derivada.
- `integral` acumula los errores sucesivos para corregir desvíos persistentes.

```cpp
double last_error = 0, integral = 0;
double kp = 0.18, ki = 0.00005, kd = 1.0;
```

La función del PID se basa en calcular la **salida de corrección** que se aplicará a los motores.

- Suma las tres componentes:
  - **P (Proporcional):** responde directamente al error actual.
  - **I (Integral):** corrige desviaciones acumuladas.
  - **D (Derivativa):** anticipa cambios bruscos en el error.

```cpp
double pid(double error)
{
    integral += error;
    double derivative = error - last_error;
    double output = (kp * error) + (ki * integral) + (kd * derivative);
    last_error = error;
    return output;
}
```

### 2. Control del movimiento de ruedas

Esta función aplica las velocidades calculadas a los motores, asegurando que no superen un rango permitido.

- Limita las velocidades entre `-10` y `10` para evitar valores excesivos.
- Asigna las mismas velocidades a las ruedas de cada lado (izquierdo y derecho).
- Permite rotaciones diferenciales para girar según el error.

```cpp
void applyWheelSpeeds(Motor *wheels[4], double leftSpeed, double rightSpeed)
{
    leftSpeed = max(-10.0, min(10.0, leftSpeed));
    rightSpeed = max(-10.0, min(10.0, rightSpeed));
    wheels[0]->setVelocity(leftSpeed);
    wheels[2]->setVelocity(leftSpeed);
    wheels[1]->setVelocity(rightSpeed);
    wheels[3]->setVelocity(rightSpeed);
}
```

### 3. Inicialización de motores y sensores

- Se obtiene cada motor por nombre y se configura para **rotación continua** (`setPosition(INFINITY)`).
- Se inicia con velocidad cero para mantener el robot detenido hasta que empiece la simulación.

```cpp
void initMotors(Robot *robot, Motor *wheels[4])
{
    const char *wheelNames[4] = {"wheel1", "wheel2", "wheel3", "wheel4"};
    for (int i = 0; i < 4; i++)
    {
        wheels[i] = robot->getMotor(wheelNames[i]);
        wheels[i]->setPosition(INFINITY);
        wheels[i]->setVelocity(0.0);
    }
}
```

Los sensores se configuran de forma similar:

- Los tres sensores IR se activan con el mismo intervalo que el ciclo del robot.
- Su función es leer la intensidad reflejada para detectar si están sobre negro o blanco.

```cpp
void initSensors(Robot *robot, DistanceSensor *ir[3])
{
    const char *irNames[3] = {"ls_left", "ls_mid", "ls_right"};
    for (int i = 0; i < 3; i++)
    {
        ir[i] = robot->getDistanceSensor(irNames[i]);
        ir[i]->enable(TIME_STEP);
    }
}
```

### 4. Lectura y clasificación de los sensores

- Obtiene el valor numérico de cada sensor IR.
- Compara con un umbral (`threshold = 700`) para determinar si detecta **negro (1)** o **blanco (0)**.
- El resultado se usa luego para calcular el error del PID.

```cpp
void readSensors(DistanceSensor *ir[3], double &left, double &mid, double &right,
                 bool &leftBlack, bool &midBlack, bool &rightBlack, double threshold)
{
    left = ir[0]->getValue();
    mid = ir[1]->getValue();
    right = ir[2]->getValue();

    leftBlack = (left > threshold);
    midBlack = (mid > threshold);
    rightBlack = (right > threshold);
}
```

### 5. Manejo del modo de alineación

Esta función se activa cuando el robot **pierde la línea central** y debe girar para reencontrarla.

- El robot gira hacia el último lado donde detectó la línea.
- Si el sensor central (`mid`) vuelve a detectar negro, se detiene la alineación.
- Si no la encuentra tras 40 pasos, retrocede y prueba el lado opuesto.
- Incluye un modo de **recuperación profunda** que combina retroceso y giro amplio.

Esto asegura que el robot pueda salir de curvas cerradas o tramos donde pierde la línea por completo.

```cpp
bool handleAlignment(Robot *robot, Motor *wheels[4], bool &aligning, int &align_dir,
                     int &alignSteps, bool &attemptOpposite, double &rotSpeed,
                     double left, double mid, double right,
                     bool leftBlack, bool midBlack, bool rightBlack)
{
    const int alignMaxSteps = 40;

    if (!aligning)
        return false;

    double leftVel = (align_dir == -1) ? -rotSpeed : rotSpeed;
    double rightVel = (align_dir == -1) ? rotSpeed : -rotSpeed;
    applyWheelSpeeds(wheels, leftVel, rightVel);
    alignSteps++;
    if (midBlack)
    {
        aligning = false;
        integral = 0;
        last_error = 0;
        alignSteps = 0;
        attemptOpposite = false;
        applyWheelSpeeds(wheels, 1.0, 1.0);
        return true;
    }
    if (alignSteps > alignMaxSteps)
    {
        if (!attemptOpposite)
        {
            for (int t = 0; t < 6 && robot->step(TIME_STEP) != -1; ++t)
                applyWheelSpeeds(wheels, -1.5, -1.5);
            align_dir = -align_dir;
            attemptOpposite = true;
            alignSteps = 0;
        }
        else
        {
            for (int t = 0; t < 10 && robot->step(TIME_STEP) != -1; ++t)
                applyWheelSpeeds(wheels, -2.0, -2.0);
            double lVel = (align_dir == -1) ? rotSpeed : -rotSpeed;
            double rVel = (align_dir == -1) ? -rotSpeed : rotSpeed;
            for (int t = 0; t < 12 && robot->step(TIME_STEP) != -1; ++t)
                applyWheelSpeeds(wheels, lVel, rVel);
            aligning = false;
            attemptOpposite = false;
            alignSteps = 0;
        }
    }
    return true;
}
```

### 6. Ejecución del control PID normal

Cuando el robot está sobre la línea, usa el PID para mantenerse centrado.

- Según los sensores activados, se calcula el **error de posición**:

  - Izquierda negra → error negativo.
  - Derecha negra → error positivo.
  - Centro negro → error cero.

- El **PID calcula la corrección** a aplicar en las ruedas.
- Se ajusta la **velocidad base dinámicamente**, reduciéndola en giros pronunciados.
- Se aplican las velocidades finales con `applyWheelSpeeds()`.

El resultado es un movimiento **suave y estable**, donde el robot compensa desviaciones sin oscilar excesivamente.

```cpp
void handlePID(Motor *wheels[4],
               double left, double mid, double right,
               bool leftBlack, bool midBlack, bool rightBlack,
               double &rotSpeed, double distance, double baseSpeed)
{
    double error = 0.0;
    if (midBlack && !leftBlack && !rightBlack)
        error = 0;
    else if (leftBlack && !midBlack && !rightBlack)
        error = -distance * 2.0;
    else if (rightBlack && !midBlack && !leftBlack)
        error = distance * 2.0;
    else if (leftBlack && midBlack && !rightBlack)
        error = -distance * 1.0;
    else if (rightBlack && midBlack && !leftBlack)
        error = distance * 1.0;
    else if (leftBlack && midBlack && rightBlack)
        error = 0;
    else if (rightBlack && midBlack && !leftBlack)
    {
        error = -distance * 2.5;
        rotSpeed = 3.5;
    }
    else if (leftBlack && midBlack && !rightBlack)
    {
        error = distance * 2.5;
        rotSpeed = 3.5;
    }
    else if (!leftBlack && !midBlack && !rightBlack)
    {
        error = (last_error > 0) ? distance : -distance;
        integral = 0;
    }
    double correction = pid(error);
    double baseSpeedDynamic = baseSpeed * (1.0 - min(0.9, fabs(error) / (distance * 3.0)));
    if (fabs(error) > distance * 2.0)
        baseSpeedDynamic *= 0.6;
    baseSpeedDynamic = max(1.2, baseSpeedDynamic);
    double leftSpeed = baseSpeedDynamic - correction;
    double rightSpeed = baseSpeedDynamic + correction;
    applyWheelSpeeds(wheels, leftSpeed, rightSpeed);
}
```

### 7. Bucle principal de simulación

Finalmente, en `main()` se integran todas las funciones.

- Se inicializan los dispositivos y parámetros.
- En cada ciclo (`robot->step(TIME_STEP)`):

  - Se leen los sensores.
  - Se determina si debe **alinearse** o continuar con el **PID normal**.
  - Si se detecta curva cerrada, se activa un **modo de rescate**.

El ciclo se repite indefinidamente mientras la simulación esté activa.

```cpp
int main(int argc, char **argv)
{
    Robot *robot = new Robot();
    Motor *wheels[4];
    DistanceSensor *ir[3];
    initMotors(robot, wheels);
    initSensors(robot, ir);
    const double ir_threshold = 700.0;
    const double distance = 3.0;
    const double baseSpeed = 5.0;
    double rotSpeed = 2.5;
    bool aligning = false;
    int align_dir = 0, alignSteps = 0;
    bool attemptOpposite = false;
    int stuckCounter = 0;
    const int stuckThreshold = 3;
    cout << fixed << setprecision(3);
    while (robot->step(TIME_STEP) != -1)
    {
        double left, mid, right;
        bool leftBlack, midBlack, rightBlack;
        readSensors(ir, left, mid, right, leftBlack, midBlack, rightBlack, ir_threshold);
        if (!aligning && ((leftBlack || rightBlack) && !midBlack))
        {
            aligning = true;
            align_dir = leftBlack ? -1 : +1;
            alignSteps = 0;
            attemptOpposite = false;
            integral = 0;
            last_error = 0;
            cout << "-- ENTER ALIGN MODE (" << (align_dir == -1 ? "LEFT" : "RIGHT") << ") --\n";
        }
        if (!aligning && ((leftBlack && !midBlack && !rightBlack) || (rightBlack && !midBlack && !leftBlack)))
        {
            if (++stuckCounter > stuckThreshold)
            {
                aligning = true;
                align_dir = leftBlack ? -1 : +1;
                alignSteps = 0;
                attemptOpposite = false;
                integral = 0;
                last_error = 0;
            }
        }
        else
            stuckCounter = 0;
        if (handleAlignment(robot, wheels, aligning, align_dir, alignSteps, attemptOpposite,
                            rotSpeed, left, mid, right, leftBlack, midBlack, rightBlack))
            continue;
        handlePID(wheels, left, mid, right, leftBlack, midBlack, rightBlack, rotSpeed, distance, baseSpeed);
    }
    delete robot;
    return 0;
}
```

---

## Resultados

El robot logra **seguir la línea negra de manera estable** tanto en trayectos rectos como en curvas moderadas, gracias a la implementación de un controlador **PID** que asegura un movimiento **suave y continuo**, evitando oscilaciones bruscas. En situaciones donde se presentan curvas cerradas o desvíos pronunciados, el sistema activa un **modo de recuperación** que realiza maniobras de giro y corrección para regresar al trayecto principal. Como resultado, se obtuvo una simulación **realista, robusta y adaptable** a diferentes escenarios dentro del entorno de **Webots**.

![Robot siguiendo la línea](.docs/resultado.gif)

## Ejecución del Proyecto en Webots

Para ejecutar este proyecto en **Webots**, sigue estos pasos:

1. **Clona el repositorio** en tu computadora:

   ```bash
   git clone https://github.com/ShinjiMC/webots-line-follower.git
   ```

2. **Abre Webots** y selecciona:

   ```
   File → Open World...
   ```

   Luego, navega hasta la carpeta del proyecto y abre el archivo:

   ```
   worlds/empty.wbt
   ```

3. **Verifica el controlador**:

   - Asegúrate de que el robot tenga asignado el controlador `pid_line` (en C++).
   - Si no, selecciónalo desde el panel izquierdo en **Robot → Controller**.

4. **Ejecuta la simulación**:

   - Haz clic en (Play) o presiona **Ctrl + T** para iniciar.
   - El robot comenzará a seguir la línea negra utilizando el algoritmo PID.

---

## Author

- **Braulio Maldonado Casilla** - [GitHub Profile](https://github.com/ShinjiMC)

## License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.
