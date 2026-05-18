const uint8_t LEFT_PWM  = 9;   
const uint8_t LEFT_IN1  = 2;   
const uint8_t LEFT_IN2  = 4;   

const uint8_t RIGHT_PWM = 10;  
const uint8_t RIGHT_IN1 = 7;   
const uint8_t RIGHT_IN2 = 8;   
int SENSOR_PINS[5] = {A0, A1, A2, A3, A4};

const uint8_t START_BTN   = 5;
const uint8_t NEAR_SENSOR = 6;

int16_t lastKnownError = 0;
int16_t previousError  = 0;
const int BASE_SPEED   = 80;
 // valoare mică
int errorSum = 0;

const float Kp = 0.5; //0.3
const float Ki = 0.01;
const float Kd = 20;

int computeError() {
  int state = 0;
  // Citim senzorii (Presupunem HIGH pe negru)
  if (digitalRead(SENSOR_PINS[0]) == LOW) state |= 0b10000;
  if (digitalRead(SENSOR_PINS[1]) == LOW) state |= 0b01000;
  if (digitalRead(SENSOR_PINS[2]) == LOW) state |= 0b00100;
  if (digitalRead(SENSOR_PINS[3]) == LOW) state |= 0b00010;
  if (digitalRead(SENSOR_PINS[4]) == LOW) state |= 0b00001;
  int currentError = 0;
  bool lineDetected = (state != 0b00000);

  if (!lineDetected) {
    if (lastKnownError < 0) return -250;
    if (lastKnownError > 0) return 250;
    return 0;
  }

  switch (state) {
    case 0b00100: currentError = 0;    break;
    case 0b01100: currentError = -50;  break;
    case 0b00110: currentError = 50;   break;
    case 0b01000: currentError = -100; break;
    case 0b00010: currentError = 100;  break;
    case 0b11000: currentError = -150; break;
    case 0b00011: currentError = 150;  break;
    case 0b10000: currentError = -200; break;
    case 0b00001: currentError = 200;  break;
    default:      currentError = lastKnownError; break;
  }

  lastKnownError = currentError;
  return currentError;
}

void driveMotors(int leftSpeed, int rightSpeed) {
  // Debug viteze calculate (opțional, ocupă mult spațiu în Serial)
  // Serial.print(" L:"); Serial.print(leftSpeed); Serial.print(" R:"); Serial.println(rightSpeed);

  leftSpeed  = constrain(leftSpeed,  -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Motor STÂNGA - Direcție și PWM
  if (leftSpeed >= 0) {
    digitalWrite(LEFT_IN1, LOW);
    digitalWrite(LEFT_IN2, HIGH);
    analogWrite(LEFT_PWM, leftSpeed);
  } else {
    digitalWrite(LEFT_IN1, HIGH);
    digitalWrite(LEFT_IN2, LOW);
    analogWrite(LEFT_PWM, abs(leftSpeed));
  }

  // Motor DREAPTA - Direcție și PWM
  if (rightSpeed >= 0) {
    digitalWrite(RIGHT_IN1, HIGH);
    digitalWrite(RIGHT_IN2, LOW);
    analogWrite(RIGHT_PWM, rightSpeed);
  } else {
    digitalWrite(RIGHT_IN1, LOW);
    digitalWrite(RIGHT_IN2, HIGH);
    analogWrite(RIGHT_PWM, abs(rightSpeed));
  }
}

void setup() {
  Serial.begin(9600); // Pornim comunicarea serială
  Serial.println("--- ROBOT LINE FOLLOWER READY ---");

  pinMode(LEFT_PWM, OUTPUT); pinMode(LEFT_IN1, OUTPUT); pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT); pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  for(int i=0; i<5; i++) pinMode(SENSOR_PINS[i], INPUT);
  pinMode(START_BTN,   INPUT_PULLUP);
  pinMode(NEAR_SENSOR, INPUT_PULLUP);

  Serial.println("Astept apasare buton CLP...");
  while(digitalRead(START_BTN) == LOW) {
    // Putem vedea starea senzorilor chiar înainte de start pentru calibrare
    // Serial.println(digitalRead(SENSOR_PINS[2])); 
    delay(10);
  }
  
  Serial.println("START!");
  delay(500);
}

void loop() {
  int error      = computeError();
  int derivative = error - previousError;
  errorSum       = (errorSum * 0.8) + error;
  errorSum       = constrain(errorSum, -1000, 1000); // anti-windup
  int correction = (error * Kp) + (derivative * Kd) + (errorSum * Ki);
  previousError  = error;
  // DEBUG SERIAL: Afișăm eroarea curentă
  //Serial.print("Error: "); Serial.print(error);
  //Serial.print(" | Correction: "); Serial.println(correction);
  driveMotors(BASE_SPEED - correction, BASE_SPEED + correction);
  //delay(10);
  // Mic delay ca să nu umplem buffer-ul serial prea repede (doar pentru debug)
  // delay(50);
}
