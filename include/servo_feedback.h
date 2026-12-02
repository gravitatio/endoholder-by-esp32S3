#pragma once
#include <cstdint>
struct ServoSample { int32_t position=0; int16_t speed=0,signed_load=0; uint16_t load=0; uint8_t voltage=0,temperature=0,status=0,moving=0; };
inline ServoSample decodeServoFeedback(const uint8_t* b) {
    // Arduino defines word(...) as makeWord(...). A local callable named word
    // silently decoded offsets 0/2/4 instead of the incoming register bytes.
    auto read_u16_le=[b](int n) { return uint16_t(b[n] | (uint16_t(b[n+1])<<8)); };
    auto signedWord=[](uint16_t w,uint16_t bit) { return int16_t((w&bit)?-int(w&(bit-1)):int(w&(bit-1))); };
    ServoSample s;
    s.position=signedWord(read_u16_le(0),0x8000); s.speed=signedWord(read_u16_le(2),0x8000);
    s.signed_load=signedWord(read_u16_le(4),0x400); s.load=uint16_t(s.signed_load<0?-s.signed_load:s.signed_load);
    s.voltage=b[6]; s.temperature=b[7]; s.status=b[9]; s.moving=b[10]; return s;
}
