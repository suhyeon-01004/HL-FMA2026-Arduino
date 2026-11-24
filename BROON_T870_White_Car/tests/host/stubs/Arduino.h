#pragma once
#include <stdint.h>
#include <iostream>
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define HIGH 1
#define INPUT 0
#define _BV(x) (1U << (x))
#define PCIF1 1
#define PCIE1 1
struct __FlashStringHelper {};
#define F(x) reinterpret_cast<const __FlashStringHelper*>(x)
extern uint32_t testMicros;
inline uint32_t micros() { return testMicros; }
inline void pinMode(uint8_t, uint8_t) {}
struct TestSerial {
 void begin(unsigned long) {}
 operator bool() const {return true;}
 void print(const __FlashStringHelper* s){std::cout<<reinterpret_cast<const char*>(s);}
 template<class T> void print(T v){std::cout<<v;}
 template<class T> void print(T v,int){std::cout<<v;}
 template<class T> void println(T v){print(v);std::cout<<'\n';}
 template<class T> void println(T v,int n){print(v,n);std::cout<<'\n';}
 void println(){std::cout<<'\n';}
};
extern TestSerial Serial;
inline void delay(unsigned long) {}
