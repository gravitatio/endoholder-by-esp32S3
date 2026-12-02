#include <unity.h>
#include <string>
#include <algorithm>
#include "rt/usb_serial.h"
#include "rt/serial_output.h"
using namespace rt;
void setUp() {} void tearDown() {}
struct Driver {
    std::string rx,tx;
    int capacity=0;
    int read(uint8_t* out,size_t n) {
        n=std::min(n,rx.size());rx.copy(reinterpret_cast<char*>(out),n);rx.erase(0,n);return int(n);
    }
    int write(const uint8_t* data,size_t n) {
        if(capacity<0)return -1;
        n=std::min(n,size_t(capacity));tx.append(reinterpret_cast<const char*>(data),n);return int(n);
    }
};
void blocked_tx_preserves_output_and_does_not_block_rx() {
    Driver driver;UsbSerialPort<Driver> port(driver);SerialOutput output;
    TEST_ASSERT_TRUE(output.line("ACK,7,STATUS,APPLIED"));
    driver.rx="HELLO,8\nSTATUS,9\n";
    for(uint64_t now=1000;now<=100000;now+=1000)output.pump(now,port);
    TEST_ASSERT_FALSE(output.empty());TEST_ASSERT_TRUE(driver.tx.empty());
    std::string received;
    while(port.available())received.push_back(char(port.read()));
    TEST_ASSERT_EQUAL_STRING("HELLO,8\nSTATUS,9\n",received.c_str());
    driver.capacity=3;
    for(uint64_t now=101000;now<=200000;now+=1000)output.pump(now,port);
    TEST_ASSERT_TRUE(output.empty());
    TEST_ASSERT_EQUAL_STRING("ACK,7,STATUS,APPLIED\n",driver.tx.c_str());
}
void rx_across_packets_preserves_every_byte() {
    Driver driver;UsbSerialPort<Driver> port(driver);
    const std::string payload=std::string(63,'a')+"\nHELLO,10\n";
    driver.rx=payload;std::string received;
    while(port.available())received.push_back(char(port.read()));
    TEST_ASSERT_EQUAL_STRING(payload.c_str(),received.c_str());
    TEST_ASSERT_EQUAL(-1,port.read());
}
void driver_error_does_not_consume_queued_output() {
    Driver driver;UsbSerialPort<Driver> port(driver);SerialOutput output;
    driver.capacity=-1;TEST_ASSERT_TRUE(output.line("INFO,11,proto=2"));
    output.pump(1000,port);TEST_ASSERT_FALSE(output.empty());
    driver.capacity=64;output.pump(2000,port);
    TEST_ASSERT_TRUE(output.empty());TEST_ASSERT_EQUAL_STRING("INFO,11,proto=2\n",driver.tx.c_str());
}
int main(){UNITY_BEGIN();RUN_TEST(blocked_tx_preserves_output_and_does_not_block_rx);RUN_TEST(rx_across_packets_preserves_every_byte);RUN_TEST(driver_error_does_not_consume_queued_output);return UNITY_END();}
