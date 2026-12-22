// Minimal Arduino/STM32 stand-ins for running DeviceA_OTA.ino on a PC
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>
#define HEX 16
#define OUTPUT 1
#define LOW 0
#define PA2 2
#define PA3 3
#define PA15 15
class Print {
public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
  size_t print(const char *s) { return write((const uint8_t *)s, strlen(s)); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t num(unsigned long long v, int base) { char b[32]; snprintf(b, sizeof b, base == 16 ? "%llX" : "%llu", v); return print(b); }
  size_t print(unsigned char v, int base = 10) { return num(v, base); }
  size_t print(int v, int base = 10) { if (base == 10 && v < 0) { print('-'); return num((unsigned long long)(-(long long)v), 10) + 1; } return num((unsigned)v, base); }
  size_t print(unsigned v, int base = 10) { return num(v, base); }
  size_t print(long v, int base = 10) { return print((int)v, base); }
  size_t print(unsigned long v, int base = 10) { return num(v, base); }
  size_t print(double v, int d = 2) { char b[32]; snprintf(b, sizeof b, "%.*f", d, v); return print(b); }
  template <class T> size_t println(T v) { size_t n = print(v); return n + print("\n"); }
  template <class T> size_t println(T v, int b) { size_t n = print(v, b); return n + print("\n"); }
  size_t println() { return print("\n"); }
};
class SerialStub : public Print {
public:
  void setRx(uint32_t) {} void setTx(uint32_t) {} void begin(unsigned long) {}
  size_t write(uint8_t c) override { putchar(c); return 1; }
};
extern SerialStub Serial;
uint32_t millis();
void delay(uint32_t);
void pinMode(uint32_t, int);
void digitalWrite(uint32_t, int);
struct ScbStub { uint32_t VTOR; };
extern ScbStub scbStub;
#define SCB (&scbStub)
extern uint32_t SystemCoreClock;
struct RccStub { uint32_t CSR; };
extern RccStub rccStub;
#define RCC (&rccStub)
#define RCC_CSR_BORRSTF  (1u << 27)
#define RCC_CSR_SFTRSTF  (1u << 28)
#define RCC_CSR_IWDGRSTF (1u << 29)
#define RCC_CSR_WWDGRSTF (1u << 30)
#define RCC_CSR_LPWRRSTF (1u << 31)
#define RCC_CSR_OBLRSTF  (1u << 25)
#define RCC_CSR_PINRSTF  (1u << 26)
#define RCC_CSR_RMVF     (1u << 23)
