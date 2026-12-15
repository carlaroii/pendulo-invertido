#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050.h"

MPU6050 sensor;

// Pines motores
const int pinPWMA = 5;
const int pinAIN2 = 2;
const int pinAIN1 = 0;
const int pinPWMB = 17;
const int pinBIN1 = 4;
const int pinBIN2 = 16;
const int pinSTBY = 15;

// Periodo de muestreo fijo: 5 ms (200 Hz)
const unsigned long PERIODO_US = 5000;
const float dt = PERIODO_US / 1000000.0;
unsigned long tiempo_prev;

// Limites
const float PWM_MAX = 255.0;        // rango de analogWrite
const float INTEGRAL_MAX = 100.0;   // limite del termino integral (anti-windup)
const float ANGULO_CAIDA = 45.0;    // si se inclina mas, se considera caido

// Variables del sensor
int16_t ax, ay, az;
int16_t gx, gy, gz;
float ang_x = 0.0;
float ang_x_prev = 0.0;

// PID
float Kp = 0.0;
float Ki = 0.0;
float Kd = 0.0;
float integral = 0.0;
float derivative = 0.0;
float previous_error = 0.0;

// Para no imprimir en cada iteracion (el Serial es lento)
int contador_print = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  sensor.initialize();

  pinMode(pinAIN2, OUTPUT);
  pinMode(pinAIN1, OUTPUT);
  pinMode(pinPWMA, OUTPUT);
  pinMode(pinBIN1, OUTPUT);
  pinMode(pinBIN2, OUTPUT);
  pinMode(pinPWMB, OUTPUT);
  pinMode(pinSTBY, OUTPUT);

  enableMotors();

  tiempo_prev = micros();
}

void loop() {
  // Esperar hasta que pase el periodo de muestreo
  if (micros() - tiempo_prev < PERIODO_US) {
    return;
  }
  tiempo_prev += PERIODO_US;

  // Leer datos del MPU6050
  sensor.getAcceleration(&ax, &ay, &az);
  sensor.getRotation(&gx, &gy, &gz);

  // Calcular angulo con acelerometro
  float accel_ang_x = atan2(ay, sqrt((float)ax * ax + (float)az * az)) * (180.0 / PI);

  // Filtro complementario
  ang_x = 0.98 * (ang_x_prev + (gx / 131.0) * dt) + 0.02 * accel_ang_x;
  ang_x_prev = ang_x;

  // PID
  float desired_angle = 0.0;
  float error = desired_angle - ang_x;

  integral += error * dt;
  integral = constrain(integral, -INTEGRAL_MAX, INTEGRAL_MAX);   // anti-windup

  derivative = (error - previous_error) / dt;
  previous_error = error;

  float motor_speed = Kp * error + Ki * integral + Kd * derivative;
  motor_speed = constrain(motor_speed, -PWM_MAX, PWM_MAX);       // saturacion

  // Si se ha caido, parar motores y reiniciar el integral
  if (abs(ang_x) > ANGULO_CAIDA) {
    motor_speed = 0.0;
    integral = 0.0;
  }

  // Control de motores
  moveMotor(pinPWMA, pinAIN1, pinAIN2, motor_speed);
  moveMotor(pinPWMB, pinBIN1, pinBIN2, motor_speed);

  // Monitor serial (cada 20 iteraciones = 10 veces por segundo)
  contador_print++;
  if (contador_print >= 20) {
    contador_print = 0;
    Serial.print("Ángulo X: "); Serial.print(ang_x);
    Serial.print(" | Error: "); Serial.print(error);
    Serial.print(" | Salida PID: "); Serial.print(motor_speed);
    Serial.print(" | Kp: "); Serial.print(Kp);
    Serial.print(" | Ki: "); Serial.print(Ki);
    Serial.print(" | Kd: "); Serial.println(Kd);
  }

  // Lectura de comandos desde Serial
  if (Serial.available()) {
    char cmd = Serial.read();
    switch (cmd) {
      case 'q': Kp += 1; break;
      case 'a': Kp -= 1; break;
      case 'w': Ki += 0.01; break;
      case 's': Ki -= 0.01; break;
      case 'e': Kd += 0.1; break;
      case 'd': Kd -= 0.1; break;
    }
  }
}

void moveMotor(int pinPWM, int pinIN1, int pinIN2, float speed) {
  if (speed > 0) {
    digitalWrite(pinIN1, HIGH);
    digitalWrite(pinIN2, LOW);
    analogWrite(pinPWM, (int)speed);
  } else {
    digitalWrite(pinIN1, LOW);
    digitalWrite(pinIN2, HIGH);
    analogWrite(pinPWM, (int)(-speed));
  }
}

void enableMotors() {
  digitalWrite(pinSTBY, HIGH);
}
