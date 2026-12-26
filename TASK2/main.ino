// task 1A

const int PWMA = 6;
const int AIN1 = A1;
const int AIN2 = A0;

const int PWMB = 5;
const int BIN1 = A2;
const int BIN2 = A3;

void setMotors(int leftSpeed, int rightSpeed)
{
  if (leftSpeed > 0)
  {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }else if (leftSpeed < 0)
  {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    leftSpeed = -leftSpeed;
  }
  else
  {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
  }
  if (rightSpeed > 0)
  {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }else if (rightSpeed < 0)
  {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    rightSpeed = -rightSpeed;
  }
  else
  {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
  }
  analogWrite(PWMA, constrain(leftSpeed, 0, 255));
  analogWrite(PWMB, constrain(rightSpeed, 0, 255));
}



// task 1B


const uint8_t CS = 10;
const uint8_t DOUT = 11;
const uint8_t ADDR = 12;
const uint8_t CLK = 13;

uint16_t adctransfer(uint8_t ch)
{
  uint16_t val = 0;
  digitalWrite(CS, LOW);
  for(uint8_t i = 0; i < 10; i++)
    {
      digitalWrite(ADDR, (i < 4) ? ((ch >> (3-i)) & 1) : LOW);
      val = (val << 1) | digitalRead(DOUT);
      digitalWrite(CLK, HIGH);
      digitalWrite(CLK, LOW);
    }
  for (uint8_t i = 0; i < 2; i++)
    {
      digitalWrite(CLK, HIGH);
      digitalWrite(CLK, LOW);
    }
  digitalWrite(CS, HIGH);
  delayMicroseconds(25);
  return val;
}

uint16_t rawSensor[5];
int v[5];

void readSensors(uint16_t s[5])
{
  adctransfer(0);
  s[0] = adctransfer(1);
  s[1] = adctransfer(2);
  s[3] = adctransfer(3);
  s[3] = adctransfer(4);
  s[4] = adctransfer(0);
}




//task 2A

// sensor callibration variables
int sensorMin[5] = {0, 0, 0, 0, 0};
int sensorMax[5] = {1000, 1000, 1000, 1000, 1000};

void calibrateSensors()
{
  for( int i = 0; i < 5; i++)
    {
      long range = sensorMax[i] - sensorMin[i];
      if (range <= 0)
      {
        v[i] = 0;
      }
      else
      {
      long calibrated = (long) (rawSensor[i] - sensorMin[i]) * 1000L / range;
      v[i] = constrain(calibrated, 0, 1000);
        
      }
    }
}

//weighted average
long lastPosition = 2000;
long error = 0;
long lastError = 0;

//Weighted Average function
long readError()
{
  long position = 0;
  long total = 0;

  for (int i = 0; i < 5; i++)
    {
      position += (long)v[i] * (i * 1000L);
      total += v[i];
    }
  
  if (total > 300)
  {
    
    lastPosition = position / total;
  }
  error = lastPosition - 2000;

  return error;
}

//PID gains
float Kp = 0.001; // varies form 0.03 to 0.1
float Ki = 0.0; //intitally zero
float Kd = 0.0; // Kd > Kp

// Motor speed
const int BASE = 100;

// PID variables
long integral = 0;
long derivative = 0;
float correction = 0;





// PID calculation function
float calculatePID(long error)
{
  float P = Kp * error;
  
  integral += error;
  integral = constrain(integral, -10000, 10000);
  float I = Ki * integral;
  

  derivative = error - lastError;
  float D = Kd *derivative;
  
  float correction = P + I + D;
  
  return correction;
}

//motor control function
void applyMotorCorrection(float correction)
{
  int leftSpeed = constrain(BASE + correction, 0, 255);
  int rightSpeed = constrain(BASE - correction, 0, 255);

  setMotors(leftSpeed, rightSpeed);
}

//line lost recovery
bool lineLost()
{
  long total = 0;
  for(int i = 0; i < 5; i++)
    {
      total += v[i];
    }
  return (total <= 300);
}

void recoverLine()
{
  integral = 0;
  //seaarch in the last known line direction
  if(lastError < 0)
  {
    // serach left
    setMotors(-70, 100);
  }
  else
  {
    // search right
    setMotors(100, -70);
  }
}

void setup()
{
  Serial.begin(115200);
  //motor pins
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  //TLC1543 pins
  pinMode(CS, OUTPUT);
  pinMode(DOUT, INPUT);
  pinMode(ADDR, OUTPUT);
  pinMode(CLK, OUTPUT);

  // stop motors instantly
  setMotors(0, 0);
  Serial.println("PID Line Follower Started");
  Serial.println("IR1, IR2, IR3, IR4, IR5, Error, Correction");
}


void loop()
{
  // read five sensors
  readSensors(rawSensor);

  // Calibrate Sensor values
  calibrateSensors();

  //calculate weighted average and error

  error = readError();


  // check whether the line is lost 
  if (lineLost())
  {
    recoverLine();
  }
  else
  {
    // calculate PID
    correction = calculatePID(error);

    // apply motor correction
    applyMotorCorrection(correction);

    // save previous error
    lastError = error;
  }
  
  // serial monitor output
  for(int i = 0; i < 5; i++)
    {
      Serial.print(v[i]);
      Serial.print(",");
    }
  Serial.print(error);
  Serial.print(",");

  Serial.println(correction);
  // fixed loop timing
  delay(5);
}