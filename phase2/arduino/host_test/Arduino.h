// Minimal Arduino API stub so dc_motor_pid.ino can be compiled and run on a PC
// against a simulated motor (see host_sim.cpp). Not used on the real board.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <string>

typedef bool boolean;
typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 1
#define FALLING 2
#define RISING 3
#define F(x) (x)
#ifndef constrain
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#endif
using std::abs;
using std::labs;

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int  digitalRead(uint8_t pin);
void analogWrite(uint8_t pin, int val);
unsigned long millis();
unsigned long micros();
void delay(unsigned long ms);
void noInterrupts();
void interrupts();
int  digitalPinToInterrupt(uint8_t pin);
void attachInterrupt(int irq, void (*isr)(), int mode);

class HostSerial {
 public:
  void begin(unsigned long) {}
  int available();
  int read();
  void print(const char *s);
  void print(char c);
  void print(int v);
  void print(long v);
  void print(unsigned int v);
  void print(unsigned long v);
  void print(double v, int digits = 2);
  template <typename T> void println(T v) { print(v); print('\n'); }
  void println(double v, int digits) { print(v, digits); print('\n'); }
  void println() { print('\n'); }
};
extern HostSerial Serial;
