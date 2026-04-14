#include <C:\School Material\ENEL200\Arduino code T3 project\sketch_jul31a\UcTTDcMotor.h>
#define encoder1 4
#define encoder2 5
//PWM values
int basePWM = 25;       // default power level (percent)
int pwmA = basePWM;
int pwmB = basePWM;

//Encoder variables.
unsigned int rpm1;
unsigned int pulse_per_turn1 = 20; 
unsigned int speed1;

unsigned int rpm2;
unsigned int pulse_per_turn2 = 20; 
unsigned int speed2;

//Ultrasonic sensor #1 pins.
const int trigPin1 = A2;  
const int echoPin1 = A1;

//Ultrasonic sensor #2 pins. 
const int trigPin2 = 2;
const int echoPin2 = 13;

//RGB LED pins.
const int distanceLight = A5;
const int connectedLight = A4;
const int errorLight = A3;

//Sensor distance pins.
float duration1, distance1;  
float duration2, distance2;

//Time control variables.
unsigned long TIME;

//Motor variables.
UcTTDcMotor motorA(D3, D9);
UcTTDcMotor motorB(D10, D11);

// ---- Robot parameters ----
const float wheelDiameter = 6.5;       // cm (adjust for your wheels)
const int ticksPerRevolution = 20;     // you set pulse_per_turn1 = 20
const float wheelCircumference = PI * wheelDiameter;
const float cmPerTick = wheelCircumference / ticksPerRevolution;

// ---- Encoder ISR with software debounce ----
volatile unsigned int pulses1 = 0;
volatile unsigned int pulses2 = 0;
volatile bool lastState1 = HIGH;
volatile bool lastState2 = HIGH;
volatile unsigned long lastTime1 = 0;
volatile unsigned long lastTime2 = 0;
const float wheelBase = 11.67;  // distance between wheels in cm (adjust for your robot)

#define DEBOUNCE_US 2500UL   // 2.5 ms debounce

ISR(PCINT2_vect) {
  unsigned long now = micros();

  bool state1 = digitalRead(encoder1);
  bool state2 = digitalRead(encoder2);

  // Encoder 1
  if (lastState1 == HIGH && state1 == LOW) { // falling edge
    if (now - lastTime1 > DEBOUNCE_US) {
      pulses1++;
      lastTime1 = now;
    }
  }
  lastState1 = state1;

  // Encoder 2
  if (lastState2 == HIGH && state2 == LOW) { // falling edge
    if (now - lastTime2 > DEBOUNCE_US) {
      pulses2++;
      lastTime2 = now;
    }
  }
  lastState2 = state2;
}

// ---- RPM calculation ----
unsigned int getRPM1(unsigned long interval_ms) {
  static unsigned int lastPulses1 = 0;
  unsigned int currentPulses;

  noInterrupts();
  currentPulses = pulses1;
  pulses1 = 0;  // reset for next interval
  interrupts();

  return (currentPulses * 60000UL) / (pulse_per_turn1 * interval_ms);
}

unsigned int getRPM2(unsigned long interval_ms) {
  static unsigned int lastPulses2 = 0;
  unsigned int currentPulses;

  noInterrupts();
  currentPulses = pulses2;
  pulses2 = 0;  // reset for next interval
  interrupts();

  return (currentPulses * 60000UL) / (pulse_per_turn2 * interval_ms);
}

// Balance motors based on RPM feedback
void balanceMotors(unsigned int rpm1, unsigned int rpm2, int basePWM, int &pwmA, int &pwmB) {
  int error = rpm1 - rpm2;     // difference in speed
  int adjust = error / 10;      // proportional correction factor (tune divisor)

  pwmA = basePWM - adjust;
  pwmB = basePWM + adjust;

  // Clamp PWM values between 0–100 (assuming your motor lib uses percent)
  if (pwmA < 0) pwmA = 0;
  if (pwmA > 100) pwmA = 100;
  if (pwmB < 0) pwmB = 0;
  if (pwmB > 100) pwmB = 100;
}

// ------------------- LED helpers -------------------
void setGreen() {
  digitalWrite(connectedLight, HIGH);
  digitalWrite(distanceLight, LOW);
  digitalWrite(errorLight, LOW);
}

void setBlue() {
  digitalWrite(connectedLight, LOW);
  digitalWrite(distanceLight, HIGH);
  digitalWrite(errorLight, LOW);
}

void setRed() {
  digitalWrite(connectedLight, LOW);
  digitalWrite(distanceLight, LOW);
  digitalWrite(errorLight, HIGH);
}

/////////////////// Movement controls
void moveForward() {
  balanceMotors(rpm1, rpm2, basePWM, pwmA, pwmB);
  motorA.forward(pwmA);
  motorB.forward(pwmB);
}

void moveBackward() {
  balanceMotors(rpm1, rpm2, basePWM, pwmA, pwmB);
  motorA.reverse(pwmA);
  motorB.reverse(pwmB);
}

// Turning left (pivot left: left motor backward, right motor forward)
void turnLeft() {
  balanceMotors(rpm1, rpm2, basePWM, pwmA, pwmB);
  motorA.forward(basePWM);   // Left motor backward
  motorB.reverse(basePWM);   // Right motor forward
}

// Turning right (pivot right: left motor forward, right motor backward)
void turnRight() {
  balanceMotors(rpm1, rpm2, basePWM, pwmA, pwmB);
  motorA.reverse(basePWM);   // Left motor forward
  motorB.forward(basePWM);   // Right motor backward
}

void stop() {
  motorA.stop();
  motorB.stop();
}

void circle() {
    // Path radius is from stopped wheel to moving wheel = wheelBase
    float circleCircumference = 2 * PI * wheelBase;   // cm
    unsigned int targetTicks = ceil(circleCircumference / cmPerTick);

    // Reset encoder counters
    unsigned long startPulses1 = pulses1;
    unsigned long startPulses2 = pulses2;

    // Move only right wheel forward (motorB). Left wheel (motorA) stays stopped
    motorA.stop();
    motorB.forward(basePWM);

    // Run until right wheel completes target ticks
    while ((pulses2 - startPulses2) < targetTicks) {
        // keep PWM steady, no balancing needed since only one wheel moves
    }

    stop();
}

// ---------------- Distance-based movement ----------------
void moveDistance(float distance_cm, bool forward = true) {
    unsigned long startPulses1 = pulses1;
    unsigned long startPulses2 = pulses2;
    unsigned int targetTicks = (distance_cm-0.5) / cmPerTick;

    if (forward) moveForward(); else moveBackward();

    while ((pulses1 - startPulses1) < targetTicks || (pulses2 - startPulses2) < targetTicks) {
        //Ultrasonice sensor #1 control
        digitalWrite(trigPin1, LOW);  
        delayMicroseconds(2);  
        digitalWrite(trigPin1, HIGH);  
        delayMicroseconds(10);  
        digitalWrite(trigPin1, LOW);  
        duration1 = pulseIn(echoPin1, HIGH, 20000);  
        distance1 = (duration1*.0343)/2; 
        if (duration1 > 0) { // valid reading
          distance1 = (duration1 * 0.0343) / 2; 
          if (distance1 > 0 && distance1 < 10) { 
              stop();
              setBlue();
              break;
          }
        }
        balanceMotors(rpm1, rpm2, basePWM, pwmA, pwmB);
    }
    
    stop();
}

//--------------------Angles----------------------
void turnAngle(float angle_deg, bool left = true) {
    // Convert angle to arc length per wheel
    float arcLength = (PI * wheelBase * angle_deg) / 360.0;  // cm each wheel travels
    unsigned long startPulses1 = pulses1;
    unsigned long startPulses2 = pulses2;
    unsigned int targetTicks = ceil(arcLength / cmPerTick);

    if (left) {
      motorA.forward(basePWM- 3);   // Left motor backward
      motorB.reverse(basePWM);   // Right motor forward
    } else {
      motorA.reverse(basePWM);   // Left motor forward
      motorB.forward(basePWM);   // Right motor backward
    }

    // Move until both wheels reach target ticks
    while (((pulses1 - startPulses1) < (targetTicks)) || ((pulses2 - startPulses2) < (targetTicks))) {
        balanceMotors(rpm1, rpm2, basePWM, pwmA, pwmB);
    }

    stop();
}

void square() {
    for (int i = 0; i < 4; i++) {
        moveDistance(10.0, true);     // forward 10 cm
        delay(500);                   // small pause for stability
        turnAngle(90, true);          // left 90 degrees
        delay(500);
    }
    stop();
}

void triangle() {
    for (int i = 0; i < 3; i++) {
        moveDistance(10.0, true);   // forward 10 cm
        delay(500);                 // small pause for stability
        turnAngle(120, true);       // turn left 120 degrees
        delay(500);
    }
    stop();
}

void parseCommand(String cmd) {
    stop();
    cmd.toUpperCase();

    if (cmd.startsWith("FORWARD")) {
        int distance_cm = cmd.substring(8).toInt();
        setGreen();
        moveDistance(distance_cm, true);
    } 
    else if (cmd.startsWith("BACKWARD")) {
        int distance_cm = cmd.substring(9).toInt();
        setGreen();
        moveDistance(distance_cm, false);;
    } 
    else if (cmd.startsWith("LEFT")) {
        int angle = cmd.substring(5).toInt();  
        if (angle % 10 != 0) angle = (angle / 10) * 10; // round down to nearest 10
        setGreen();
        turnAngle(angle, true);
    } 
    else if (cmd.startsWith("RIGHT")) {
        int angle = cmd.substring(6).toInt();
        if (angle % 10 != 0) angle = (angle / 10) * 10; // round down to nearest 10
        setGreen();
        turnAngle(angle, false);
    } else if (cmd.startsWith("CIRCLE")) {
      setGreen();
      circle();
    } else if (cmd.startsWith("SQUARE")) {
      setGreen();
      square();
    } else if (cmd.startsWith("TRIANGLE")) {
      setGreen();
      triangle();
    } else {
        setRed();
    }
}


void setup() {  
  Serial.begin(9600);  
  //Ultrasonic sensor #1 pin setup.
	pinMode(trigPin1, OUTPUT);  
	pinMode(echoPin1, INPUT);

  //Motor setup.
  motorA.init();
  motorB.init();

  //RGB LED pin setup.
  pinMode(distanceLight, OUTPUT);
  pinMode(connectedLight, OUTPUT);
  pinMode(errorLight, OUTPUT);

  //RPM Setup
  rpm1 = 0;
  pulses1 = 0;

  rpm2 = 0;
  pulses2 = 0;

  TIME = 0;

  //Encoder pins setup.
  pinMode(encoder1, INPUT_PULLUP);
  pinMode(encoder2, INPUT_PULLUP);

  // Enable pin change interrupt for D0–D7 (PORTD)
  PCICR |= (1 << PCIE2);        // enable PCINT[23:16]
  PCMSK2 |= (1 << PCINT20);     // enable PCINT20 (D4)
  PCMSK2 |= (1 << PCINT21);   // D5

}  

void loop() {
  unsigned long interval = millis() - TIME;
  if (millis()- TIME >= 100) {
    TIME = millis();

    //Ask for input and get movement
    if (Serial.available()) {
      String command = Serial.readStringUntil('\n');
      command.trim();
      parseCommand(command);
    }
        //Ultrasonice sensor #1 control
    digitalWrite(trigPin1, LOW);  
    delayMicroseconds(2);  
    digitalWrite(trigPin1, HIGH);  
    delayMicroseconds(10);  
    digitalWrite(trigPin1, LOW);  
    duration1 = pulseIn(echoPin1, HIGH);  
    distance1 = (duration1*.0343)/2; 

    //Ultrasonice sensor #2 control
    digitalWrite(trigPin2, LOW);  
    delayMicroseconds(2);  
    digitalWrite(trigPin2, HIGH);  
    delayMicroseconds(10);  
    digitalWrite(trigPin2, LOW);  
    duration2 = pulseIn(echoPin2, HIGH);  
    distance2 = (duration2*.0343)/2; 
        
    Serial.print("Distance 1: ");
    Serial.println(distance1);

    Serial.print("Distance 2: ");
    Serial.println(distance2);

    rpm1 = getRPM1(interval);
    rpm2 = getRPM2(interval);

  }
}
