
// Moto A(Left) pin Definitions
const int PWMA = 6; // D6
const int AIN1 = A1;
const int AIN2 = A0;


// Moto B(Right) pin Definitions
const int PWMB = 5; // D5
const int BIN1 = A2;
const int BIN2 = A3;


// Helper function to control both motors easily
// Positive speed = forward, Negative speed = Backward, 0 = stop

void setMotors(int leftSpeed, int rightSpeed){

  // Left Motor (A) Direction
  if (leftSpeed > 0){
    //left motor forward
    digitalWrite(AIN1,LOW);
    digitalWrite(AIN2,HIGH);
    
  } else if (leftSpeed < 0) {
    // left motor backward
    digitalWrite(AIN1,HIGH);
    digitalWrite(AIN2,LOW);
    leftSpeed = -leftSpeed;
    
  } else {
    //left motor free

    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
  }

  

  // Right Motor (B) Direction
  if (rightSpeed > 0){
    //right motor forward
    digitalWrite(BIN1,LOW);
    digitalWrite(BIN2,HIGH);
    
  } else if (rightSpeed < 0) {
    // right motor backward
    digitalWrite(BIN1,HIGH);
    digitalWrite(BIN2,LOW);
    rightSpeed = -rightSpeed;
    
  } else {
    //right motor free

    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
  }


  // Constraints PWM values between 0 and 255 abd apply speed
  analogWrite(PWMA, constrain(leftSpeed, 0, 255));
  analogWrite(PWMB, constrain(rightSpeed, 0, 255));
  
}

void stop(){
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  delay(100);
  // digitalWrite(BIN1, LOW);
  // digitalWrite(BIN2, LOW);
  // digitalWrite(AIN1, LOW);
  // digitalWrite(AIN2, LOW);

  
}

void setup(){

  // Initialize motor for debugging
  Serial.begin(9600);

  // Set all motor control pins as outputs
  // left motor 
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  // right motor 
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);



  const int lSpeed = 155; // for matching 25cm radious
  const int rSpeed = 195; // time in ms for complete circle
  const int waitTime = 2140; // in ms
  
  // left loop anticlock wise
  // left wheel slower than right weel
  Serial.println("Starting left loop....");
  setMotors(lSpeed, rSpeed); 
  delay(waitTime); 

  stop();
  
  // right loop anticlock wise
  // right wheel slower than left weel
  Serial.println("Starting right loop....");
  setMotors(rSpeed, lSpeed); 
  delay(waitTime); 

  stop();
  
}

void loop(){
  // delay (100);
}