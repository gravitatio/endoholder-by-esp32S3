#include <unity.h>
#include <cstring>
#include <initializer_list>
#include "rt/protocol.h"
using namespace rt;
void setUp(){} void tearDown(){}
void examples(){
    Command c;
    TEST_ASSERT_EQUAL_STRING("UNKNOWN_COMMAND",parseCommand("INIT,1",c));
    TEST_ASSERT_EQUAL_UINT32(1,c.seq);
    TEST_ASSERT_EQUAL_STRING("INIT",c.name);
    TEST_ASSERT_EQUAL_STRING("INVALID_NUMBER",parseCommand("TARGET,2,7,nan,0,0,250",c));
    TEST_ASSERT_EQUAL_STRING("INVALID_TTL",parseCommand("TARGET,3,7,0,0,0,0",c));
    TEST_ASSERT_NULL(parseCommand("TARGET,4294967295,7,-1e-2,2,3,50",c));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX,c.seq);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,-.01f,c.pose.x_mm);
    TEST_ASSERT_NULL(parseCommand("PARAM_SET,4,0,load_low=120,load_high=100",c));
    TEST_ASSERT_EQUAL_STRING("load_low=120,load_high=100",c.fields);
}
void bad_fields(){
    Command c;
    for(const char* line:{"ZERO,4294967296","ZERO,-1","ZERO, 1","FEED,1,2147483648",
                          "TARGET,2,7,1e99,0,0,250","TARGET,2,7,0x1p0,0,0,250"})
        TEST_ASSERT_EQUAL_STRING_MESSAGE("INVALID_NUMBER",parseCommand(line,c),line);
    for(const char* line:{"","ZERO,1,","TARGET,2,,0,0,0,250","STOP,","HB,1,7,8","PARAM_SET,1,0,=2"})
        TEST_ASSERT_EQUAL_STRING_MESSAGE("PARSE",parseCommand(line,c),line);
    TEST_ASSERT_EQUAL_STRING("OUT_OF_RANGE",parseCommand("TORQUE,5,2",c));
    TEST_ASSERT_NULL(parseCommand("FEED,1,-2147483647",c));
    TEST_ASSERT_EQUAL_INT32(-2147483647,c.value);
}
void fragmented_and_overlong(){
    LineReader reader;
    int n=0;
    for(const char* p="HELLO,1\r\nSTOP,2\n";*p;++p)
        if(reader.push(*p)==LineReader::Result::Line)
            TEST_ASSERT_EQUAL_STRING(n++?"STOP,2":"HELLO,1",reader.line());
    TEST_ASSERT_EQUAL(2,n);
    for(size_t i=0;i<513;i++) reader.push('X');
    TEST_ASSERT_EQUAL_INT(int(LineReader::Result::TooLong),int(reader.push('\n')));
    reader.push('S');reader.push('\0');reader.push('X');
    TEST_ASSERT_EQUAL_INT(int(LineReader::Result::Malformed),int(reader.push('\n')));
    reader.push('A');
    TEST_ASSERT_EQUAL_INT(int(LineReader::Result::Line),int(reader.push('\n')));
    TEST_ASSERT_EQUAL_STRING("A",reader.line());
}
void duplicate_discrete_and_wrap(){
    ReplyCache cache;
    using M=ReplyCache::Match;
    const char* reply=nullptr;
    TEST_ASSERT_TRUE(cache.reserve(5,"START,5",reply)==M::New);
    TEST_ASSERT_TRUE(cache.reserve(5,"START,5",reply)==M::Pending);
    TEST_ASSERT_TRUE(cache.reserve(5,"ZERO,5",reply)==M::Conflict);
    cache.complete(5,"ACK,5,START,ACCEPTED");
    TEST_ASSERT_TRUE(cache.reserve(5,"START,5",reply)==M::Replay);
    TEST_ASSERT_EQUAL_STRING("ACK,5,START,ACCEPTED",reply);
    TEST_ASSERT_TRUE(newerSeq(0,UINT32_MAX));
    TEST_ASSERT_FALSE(newerSeq(UINT32_MAX,0));
    TEST_ASSERT_FALSE(newerSeq(0x80000000u,0));
}
int main(){UNITY_BEGIN();RUN_TEST(examples);RUN_TEST(bad_fields);RUN_TEST(fragmented_and_overlong);RUN_TEST(duplicate_discrete_and_wrap);return UNITY_END();}
