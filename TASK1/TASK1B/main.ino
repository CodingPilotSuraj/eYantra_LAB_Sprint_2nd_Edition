#include <stdint.h>

const uint8_t CS = 10, DOUT = 11, ADDR = 12, CLK = 13;
const uint16_t BLACK = 150;
const uint32_t THRESH = 150;
unsigned long nextT = 0;

uint16_t adcTransfer(uint8_t ch) {
  uint16_t val = 0;
  digitalWrite(CS, LOW);
  for(uint8_t i = 0; i<10; i++) {
    digitalWrite(ADDR, (i < 4) ? ((ch >> (3-i)) & 1) : LOW);
    val = (val <<1) | digitalRead(DOUT);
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

const char* getPair(const uint16_t s[5]) {
  uint32_t num = 0, den = 0;
  for(uint8_t i=0; i<5; i++){
    uint16_t v = (s[i] > BLACK) ? (s[i] - BLACK) : 0;
    num += (uint32_t)v * (i * 1000UL);
    den += v;
  }
  if (den < THRESH) return "0";
  uint32_t pos = num / den;
  if (pos < 1000) return "1-2";
  if (pos < 2000) return "2-3";
  if (pos < 3000) return "3-4";
  return "4-5";
}

void setup() {
  Serial.begin(115200);
  pinMode(CS, OUTPUT);
  pinMode(DOUT, INPUT);
  pinMode(ADDR, OUTPUT);
  pinMode(CLK, OUTPUT);
  digitalWrite(CS, HIGH);
  digitalWrite(CLK, LOW);
  digitalWrite(ADDR, LOW);
  Serial.println("millis,pair");
  nextT = millis();
}

void loop() {
  unsigned long now = millis();
  if (now >= nextT) {
    nextT += 50;
    uint16_t s[5];
    readSensors(s);
    Serial.print(now);
    Serial.print(',');
    Serial.println(getPair(s));
  }
}



