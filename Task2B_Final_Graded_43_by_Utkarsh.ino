#include <stdint.h>

const int PWMA = 6, AIN1 = A1, AIN2 = A0;
const int PWMB = 5, BIN1 = A2, BIN2 = A3;
const uint8_t CS = 10, DOUT = 11, ADDR = 12, CLK = 13;
const int TRIG = 3, ECHO = 2;

const int BASE_SPD = 155;
const int MIN_CRUISE = 90;
const int MIN_SPD = -180;
const int MAX_SPD = 255;

float kp = 0.090;
float kd = 0.55;         //was 0.85

enum State {
  ST_FOLLOW,
  ST_PROBE,
  ST_GAP,
  ST_TR,
  ST_TL,
  ST_UTURN,
  ST_RECOVER
};

int st = ST_FOLLOW;
long prevErr = 0;
int lastDir = 1;
bool lastEdge = false;
bool resetD = true;

bool afterUturn = false;
int lastChoice = 0;
bool inJunc = false;
bool seenCross = false;
int lastBrDir = 0;
int brTicks = 0;

unsigned long lastLoop = 0;
unsigned long lastPrint = 0;
unsigned long lastPing = 0;
unsigned long tStart = 0;
unsigned long lastTurnEnd = 0; 
unsigned long lastBrMs = 0;
unsigned long allWhiteMs = 0;
unsigned long lastGapMs = 0;      //Added this global variable
int boxHits = 0;                  //Added this global variable
bool tCleared = false;
float distCm = 999.0;

void setMotors(int L, int R) {
  if (L > 0) { digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH); }
  else if (L < 0) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); L = -L; }
  else { digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); }

  if (R > 0) { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); }
  else if (R < 0) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); R = -R; }
  else { digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW); }

  analogWrite(PWMA, constrain(L, 0, 255));
  analogWrite(PWMB, constrain(R, 0, 255));
}

uint16_t adcTransfer(uint8_t ch) {
  uint16_t val = 0;
  digitalWrite(CS, LOW);
  for(uint8_t i = 0; i < 10; i++) {
    digitalWrite (ADDR, (i < 4) ? ((ch >> (3 - i)) & 1) : LOW);
    val = (val <<1 ) | digitalRead(DOUT);
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }
  for (uint8_t i = 0; i < 2; i++) {
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }
  digitalWrite(CS, HIGH);
  delayMicroseconds(25);
  return val;
}

void readSensors(uint16_t s[5]) {
  adcTransfer(0);
  s[0] = adcTransfer(1);
  s[1] = adcTransfer(2);
  s[2] = adcTransfer(3);
  s[3] = adcTransfer(4);
  s[4] = adcTransfer(0);
}

void updateDist(unsigned long now) {
  if (now - lastPing < 40) return;
  lastPing = now;
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long t = pulseIn(ECHO, HIGH, 6000);
  distCm = (t == 0) ? 999.0 : (t * 0.0343 / 2.0);
  if (distCm < 17.0) boxHits++;      //added newline
  else boxHits = 0;                  //added newline
}

void startTurn(int ns, unsigned long now) {
  st = ns;
  tStart = now;
  tCleared = false;
  brTicks = 0;
  inJunc = false;
  seenCross = false;
  resetD = true;
  lastDir = (ns == ST_TR) ? 1 : -1;
}

void setup() {
  Serial.begin(115200);
  Serial.println("ms, st,  cm, b, err, L, R");
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(CS, OUTPUT); pinMode(DOUT, INPUT);
  pinMode(ADDR, OUTPUT); pinMode(CLK, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  digitalWrite(CS, HIGH); digitalWrite(CLK, LOW);
  digitalWrite(ADDR, LOW); digitalWrite(TRIG, LOW);
  setMotors(0, 0);
  lastLoop = millis();
  lastPrint = lastLoop;
}

void loop() {
  unsigned long now = millis();
  if (now - lastLoop < 5 ) return;
  lastLoop = now;

  if (st == ST_FOLLOW || st == ST_GAP || st == ST_PROBE) {
    updateDist(now);
  }

  uint16_t raw[5];
  readSensors(raw);
  bool b[5];
  long wSum = 0, tot = 0;
  uint16_t maxRaw = 0;

  for (int i = 0; i < 5; i++) {
    if (raw[i] > maxRaw) maxRaw = raw[i];
    long v = ((long) raw[i] -150) * 1000L / 800L;
    v = constrain(v, 0L, 1000L);
    b[i] = (v >= 780);
    if (v >= 150) {
      wSum += v * (i * 1000L);
      tot += v;
    }
  }

  bool line = (maxRaw >= 780) && (tot >= 450);            //was maxRaw >= 720 & tot >= 300
  bool allW = line && b[0] && b[1] && b[2] && b[3] && b[4];
  bool bothBr = line && b [0] && b[4];
  bool rBr = line && !bothBr && b[4] && (b[2] || b[1]);
  bool lBr = line && !bothBr && b[0] && (b[2] || b[3]);
  bool sideBr  = (now > 450) && (now - lastTurnEnd > 140) && (rBr || lBr);
  bool crossBr = (now > 450) && (now - lastTurnEnd > 140) && bothBr;

  if (allW) {
    if (allWhiteMs == 0) allWhiteMs = now;
    if (now > 1500 && (now - allWhiteMs) >= 260) {
      setMotors(0, 0);
      while (true) delay(100);
    }
  } else {
    allWhiteMs = 0;
  }

  long err = 0;
  int L = 0, R = 0;

  switch (st) {
    case ST_FOLLOW: {
      if (boxHits >= 2 && (now - lastTurnEnd > 250)) {    //replaced this line
        Serial.print("UT:"); Serial.println(distCm);      //replaced this line
        boxHits = 0;                                      //replaced this line
        st = ST_UTURN;
        tStart = now;
        tCleared = false;
        inJunc = false;
        seenCross = false;
        brTicks = 0;
        distCm = 999.0;
        lastPing = now;
        setMotors(-120, -120);
        delay(25);
        L = 160; R = -160;
        break;
      }

      int cap = (distCm < 26.0) ? 95 : BASE_SPD;

      if (crossBr) {
        seenCross = true;
        inJunc = true;
        lastBrMs = now;
        lastBrDir = 2;
        brTicks = 0;
        resetD = true;
        L = (afterUturn && lastChoice == 0) ? MIN_CRUISE : cap;
        R = L;
        break;
      }
      
      if (seenCross && !bothBr) {
      seenCross = false;
      if (afterUturn && lastChoice == 0 && (now - lastBrMs) < 160) {
        afterUturn = false;
        lastChoice = 1;
        startTurn (ST_TR, now);
        L = 140; R = -75;
        break;
        } 
      }
  
      if (sideBr) {
        brTicks++;
        lastBrMs = now;
        lastBrDir = rBr ? 1 : -1;
    
        if (afterUturn && lastChoice == 0 && brTicks >= 2) {
          int dir = lBr ? -1: 1;
          afterUturn = false;
          lastChoice = dir;
          startTurn((dir > 0) ? ST_TR : ST_TL, now);
          L = (dir > 0) ? 140 : -75;
          R = (dir > 0) ? -75 : 140;
          break;
        }
    
        inJunc = true;
        resetD = true;
        L = (afterUturn && lastChoice == 0) ? MIN_CRUISE : cap;
        R = L;
        break;
      } else {
        brTicks = 0;
      }
    
      if (line) {
        if (inJunc && (now - lastBrMs >= 25)) {
          inJunc = false;
          if (afterUturn && lastChoice != 0) afterUturn = false;
          lastChoice = 0;
        }
    
        long pos = wSum / tot;
        err = pos - 2000;

        if (lastGapMs > 0 && (now - lastGapMs) < 120) { lastEdge = false; }
        else if (b[4] && !b[0]) { lastDir = 1; lastEdge = true; }
        else if (b[0] && !b[4]) { lastDir = -1; lastEdge = true; }
        else if (abs(err) > 650) { lastDir = (err > 0) ? 1 : -1; lastEdge = true; }
        else { lastEdge = false; }
    
        if (resetD) {prevErr = err; resetD = false; }
        long deriv = constrain(err - prevErr, -400L, 400L) ;                   //was err - prevErr
        prevErr = err;
    
        int corr = (int)(kp * err + kd * deriv);
        int dyn = constrain(cap - (int)(abs(err) / 22), MIN_CRUISE, cap);
        L = constrain(dyn + corr, MIN_SPD, MAX_SPD);
        R = constrain(dyn - corr, MIN_SPD, MAX_SPD);
      } else if (lastBrMs > 0 && now - lastBrMs < 140) { //else if (now - lastBrMs < 140) {  //else if (lastBrMs > 0 && now - lastBrMs < 140)
        st = ST_PROBE;
        tStart = now;
        resetD = true;
        L = 125; R = 125; 
      } else if (!lastEdge) {
        st = ST_GAP;
        tStart = now;
        resetD = true;
        L = 135; R = 135;
      } else {
        st = ST_RECOVER;
        resetD = true;
        L =  lastDir * 145;
        R = -lastDir * 145;
      }
      break;
    }
  
    case ST_PROBE: {
      if (line) {
        st = ST_FOLLOW;
        resetD = true;
        L = 125; R = 125;
      } else if (now - tStart >= 55) {
        int dir = (lastBrDir == 2) ? 1 : lastBrDir;
        if (afterUturn && lastChoice != 0) {
          dir = lastChoice;
          afterUturn = false;
          lastChoice = 0;
        } else if (lastBrDir == 2) {
          lastChoice = dir;
        }
        startTurn((dir > 0) ? ST_TR : ST_TL, now);
        L = (dir > 0) ? 140 : -75;
        R = (dir > 0) ? -75 : 140;
      } else {
        L = 125; R = 125;
      }
      break;
    }
  
    case ST_GAP: {
      if (line) {
        lastGapMs = now;
        st = ST_FOLLOW;
        resetD = true;
        L = 135; R = 135;
      } else if (now - tStart >= 240) {
        st = ST_RECOVER;
        L =  lastDir * 145;
        R = -lastDir * 145;
      } else {
        L = 135; R = 135;
      }
      break;
    }
  
    case ST_TR: {
      unsigned long el = now - tStart;
      if (!b[2] || el >= 160) tCleared = true;
      if (tCleared && el >= 75 && line && b[2] && !b[4] && !b[0]) {
        st = ST_FOLLOW;
        lastTurnEnd = now;
        resetD = true;
        L = MIN_CRUISE; R = MIN_CRUISE;
      } else if (el > 900) {
        st = ST_RECOVER;
      } else {
        L = 140; R = -75;
      }
      break;
    }
  
    case ST_TL: {
      unsigned long el = now - tStart;
      if (!b[2] || el >= 160) tCleared = true;
      if (tCleared && el >= 75 && line && b[2] && !b[0] && !b[4]) {
        st = ST_FOLLOW;
        lastTurnEnd = now;
        resetD = true;
        L = MIN_CRUISE; R = MIN_CRUISE;
      } else if (el > 900) {
        st = ST_RECOVER;
      } else {
        L = -75; R = 140;
      }
      break;
    }
  
    case ST_UTURN: {
      unsigned long el = now - tStart;
      if (!line || el >= 120) tCleared = true;
      if (tCleared && el >= 220 && line && (b[1] || b[2] || b[3])) {  //added b[1]
        st = ST_FOLLOW;
        lastTurnEnd = now;
        afterUturn = true;
        distCm = 999.0;
        boxHits = 0;    //added new line
        lastPing = now;
        resetD = true;
        L = MIN_CRUISE; R = MIN_CRUISE;
      } else if (el > 650) {    //was 1100
        st = ST_RECOVER;
        afterUturn = true;
        distCm = 999.0;
        boxHits = 0;     //added new line
        lastPing = now;
        lastDir = 1;
      } else {
        L = 160; R = -160;
      }
      break;
    }
  
    case ST_RECOVER: {
      if (line && (b[1] || b[2] || b[3])) {
        st = ST_FOLLOW;
        resetD = true;
        L = MIN_CRUISE; R = MIN_CRUISE;
      } else {
        L =  lastDir * 145;
        R = -lastDir * 145;
      }
      break;
    }
  }

  setMotors(L, R);

  if (now - lastPrint >= 50) {
    lastPrint = now;
    Serial.print(now); Serial.print(',');
    Serial.print(st); Serial.print(',');
    Serial.print((int)distCm); Serial.print(',');
    for (int i = 0; i < 5; i++) Serial.print(b[i] ? '1' : '0');
    Serial.print(','); Serial.print(err);
    Serial.print(','); Serial.print(L);
    Serial.print(','); Serial.println(R); 
  }
  delay(15);
}
