//hello

const int PWMA = 6;
const int AIN1 = A1;
const int AIN2 = A0;
const int PWMB = 5;
const int BIN1 = A2;
const int BIN2 = A3;

const int CS = 10;
const int DOUT = 11;
const int ADDR = 12;
const int CLK = 13;

const int BLACK = 130;
const int WHITE = 930;
int v[5];

float Kp = 0.08;
float Ki = 0.0;
float Kd = 0.6;

const int BASE = 100;
const int MAX_SPEED = 200;
const int MIN_SPEED = -100;
const int TURN_FAST = 120;
const int TURN_BACK = -100;

long lastPosition = 2000;
long previousError = 0;
long integral = 0;
int lastSide = 0;
int printCount = 0;

void setMotor(int in1, int in2, int pwm, int speed)
{
  digitalWrite(in1, speed < 0 ? HIGH : LOW);
  digitalWrite(in2, speed > 0 ? HIGH : LOW);
  analogWrite(pwm, constrain(abs(speed), 0, 255));
}

void setMotors(int left, int right)
{
  setMotor(AIN1, AIN2, PWMA, left);
  setMotor(BIN1, BIN2, PWMB, right);
}

int adcTransfer(byte ch)
{
  int value = 0;
  digitalWrite(CS, LOW);
  delayMicroseconds(2);
  for(int i =0; i < 10; i++){
    digitalWrite(ADDR, (i < 4) ? ((ch >> (3 - i) & 1)) : LOW);
    value = (value << 1) | digitalRead(DOUT);
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }
    digitalWrite(CS, HIGH);
  delayMicroseconds(25);
  return value;
}

void readSensors()
{
  adcTransfer(0);
  for(int i = 0; i < 5; i++)
    {
      int raw = adcTransfer(i+1);
      long x = (long)(raw - BLACK) * 1000L / (WHITE - BLACK);
      v[i] = constrain(x, 0, 1000);
      if (v[i] < 100) v[i] = 0;
    }
}

void setup()
{
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  
  pinMode(CS, OUTPUT);
  pinMode(DOUT, INPUT);
  pinMode(ADDR, OUTPUT);
  pinMode(CLK, OUTPUT);
  digitalWrite(CS, HIGH);
  digitalWrite(CLK, LOW);

  setMotors(0, 0);
}

void loop()
{
  readSensors();
  long position = 0;
  long total = 0;
  int brightest = 0;
  for(int i = 0; i < 5; i++)
    {
      position += (long)v[i] * (i * 1000L);
      total += v[i];
      brightest = max(brightest, v[i]);
    }
  if (v[0] > 700 && v[4] < 300) lastSide = -1;
  else if (v[4] > 700 && v[0] < 300) lastSide = 1;
  else if (v[2] > 700 && v[0] < 300 && v[4] < 300) lastSide = 0;

  if (brightest < 600)
  {
    integral = 0;
    int side = lastSide;
    if(side == 0) side = (previousError < 0) ? -1 : 1;

    if (side < 0) setMotors(TURN_BACK, TURN_FAST);
    else setMotors(TURN_FAST, TURN_BACK);
  }
  else
  {
    lastPosition = position / total;
    long error = lastPosition - 2000;
    integral = constrain(integral+ error, -10000L, 10000L);
    long derivative = error - previousError;
    previousError = error;

    int correction = Kp * error + integral + Kd * derivative;
    int left = constrain(BASE + correction, MIN_SPEED, MAX_SPEED);
    int right = constrain(BASE - correction, MIN_SPEED, MAX_SPEED);
    setMotors(left, right);
  }

  if (++printCount >= 40)
  {
    printCount = 0;
    Serial.println(previousError);
  }
  delay(5);
}