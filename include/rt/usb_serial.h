#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace rt {
// Driver read/write must return immediately; zero means retry on a later tick.
// A small RX cache supplies the byte-stream interface used by the line parser.
template<class Driver> class UsbSerialPort {
public:
    explicit UsbSerialPort(Driver& driver):driver_(driver) {}
    int available() {
        if(head_==used_) {
            const int n=driver_.read(rx_,sizeof(rx_));
            head_=0;used_=n>0?size_t(n):0;
        }
        return int(used_-head_);
    }
    int read() { return available()?rx_[head_++]:-1; }
    // IDF has no free-space query. This is a bounded attempt size, not a
    // guarantee: write() may return zero, and SerialOutput retains those bytes.
    int availableForWrite() const { return PacketBytes; }
    size_t write(const uint8_t* bytes,size_t n) {
        if(!n)return 0;
        const int sent=driver_.write(bytes,std::min(n,size_t(PacketBytes)));
        return sent>0?size_t(sent):0;
    }
    size_t write(uint8_t byte) { return write(&byte,1); }
private:
    static constexpr int PacketBytes=64;
    Driver& driver_;
    uint8_t rx_[PacketBytes]={};
    size_t head_=0,used_=0;
};
} // namespace rt
