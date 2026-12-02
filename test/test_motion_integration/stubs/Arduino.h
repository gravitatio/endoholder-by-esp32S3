#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <string>
#include <sstream>
#include <cstdarg>
#define IRAM_ATTR
#define SERIAL_8N1 0
struct hw_timer_t {};
extern uint32_t fakeNow;
inline uint32_t millis() { return fakeNow; }
inline void delay(uint32_t ms) { fakeNow += ms; }
struct FakeSerial {
    std::string output;
    void begin(int, int=0, int=0, int=0) {}
    void end() {}
    int available() { return 0; }
    int availableForWrite() { return 256; }
    int read() { return -1; }
    void write(int) {}
    operator bool() const { return true; }
    template<class T> void print(const T& v) { std::ostringstream o; o<<v; output+=o.str(); }
    void print(float v, int precision) { char b[64]; std::snprintf(b,sizeof(b),"%.*f",precision,(double)v); output+=b; }
    void println() { output+="\r\n"; }
    template<class T> void println(const T& v) { print(v); println(); }
    void printf(const char* fmt, ...) { char b[1024]; va_list a; va_start(a,fmt); std::vsnprintf(b,sizeof(b),fmt,a); va_end(a); output+=b; }
};
extern FakeSerial Serial, Serial1;
