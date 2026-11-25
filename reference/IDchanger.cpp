#include <Arduino.h>
#include <SCServo.h>

#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>

#include "project_config.h"

namespace
{
constexpr size_t COMMAND_BUFFER_SIZE = 64;
constexpr uint8_t MAX_SERVO_ID = 253;

SMS_STS smsSts;
char commandBuffer[COMMAND_BUFFER_SIZE]{};
size_t commandLength = 0;
bool discardCommand = false;
bool ignoreLineFeed = false;

bool parseId(const char *token, uint8_t &id)
{
    if (token == nullptr || *token == '\0') return false;
    errno = 0;
    char *end = nullptr;
    const long value = strtol(token, &end, 10);
    if (errno == ERANGE || end == token || *end != '\0' || value < 0 ||
        value > MAX_SERVO_ID)
        return false;
    id = static_cast<uint8_t>(value);
    return true;
}

void printHelp()
{
    Serial.println("Commands:");
    Serial.println("  PING <id>");
    Serial.println("  SETID <old_id> <new_id>");
    Serial.println("  HELP");
    Serial.println("ID range: 0..253; connect one servo while changing its ID.");
}

void pingServo(const uint8_t id)
{
    if (smsSts.Ping(id) == id)
        Serial.printf("OK,PING,%u\r\n", static_cast<unsigned>(id));
    else
        Serial.printf("ERR,PING,%u,NO_REPLY\r\n", static_cast<unsigned>(id));
}

void changeServoId(const uint8_t oldId, const uint8_t newId)
{
    if (smsSts.Ping(oldId) != oldId)
    {
        Serial.printf("ERR,SETID,%u,SOURCE_NOT_FOUND\r\n",
                      static_cast<unsigned>(oldId));
        return;
    }
    if (oldId == newId)
    {
        Serial.printf("OK,SETID,%u,UNCHANGED\r\n", static_cast<unsigned>(oldId));
        return;
    }
    if (smsSts.Ping(newId) == newId)
    {
        Serial.printf("ERR,SETID,%u,DESTINATION_IN_USE\r\n",
                      static_cast<unsigned>(newId));
        return;
    }

    if (smsSts.unLockEprom(oldId) != 1)
    {
        Serial.printf("ERR,SETID,%u,EPROM_UNLOCK_FAILED\r\n",
                      static_cast<unsigned>(oldId));
        return;
    }

    const int writeAck = smsSts.writeByte(oldId, SMS_STS_ID, newId);
    delay(20);
    if (smsSts.Ping(newId) != newId || smsSts.readByte(newId, SMS_STS_ID) != newId)
    {
        // The ID may have changed even if the write acknowledgement was lost.
        const uint8_t lockId = smsSts.Ping(newId) == newId ? newId : oldId;
        const bool locked = smsSts.LockEprom(lockId) == 1;
        Serial.printf("ERR,SETID,%u,VERIFY_FAILED,lock_id=%u,lock=%s,write_ack=%d\r\n",
                      static_cast<unsigned>(oldId), static_cast<unsigned>(lockId),
                      locked ? "OK" : "FAILED", writeAck);
        return;
    }

    if (smsSts.LockEprom(newId) != 1)
    {
        Serial.printf("ERR,SETID,%u,CHANGED_BUT_EPROM_LOCK_FAILED\r\n",
                      static_cast<unsigned>(newId));
        return;
    }
    Serial.printf("OK,SETID,%u,%u,write_ack=%d\r\n",
                  static_cast<unsigned>(oldId), static_cast<unsigned>(newId), writeAck);
}

void processCommand(char *line)
{
    char *tokens[4]{};
    size_t count = 0;
    char *cursor = line;
    while (*cursor != '\0')
    {
        while (*cursor == ' ' || *cursor == '\t') ++cursor;
        if (*cursor == '\0') break;
        if (count == sizeof(tokens) / sizeof(tokens[0]))
        {
            Serial.println("ERR,FORMAT");
            return;
        }
        tokens[count++] = cursor;
        while (*cursor != '\0' && *cursor != ' ' && *cursor != '\t') ++cursor;
        if (*cursor != '\0') *cursor++ = '\0';
    }

    if (count == 0) return;
    if (strcmp(tokens[0], "HELP") == 0 && count == 1)
    {
        printHelp();
        return;
    }
    if (strcmp(tokens[0], "PING") == 0 && count == 2)
    {
        uint8_t id = 0;
        if (!parseId(tokens[1], id))
        {
            Serial.println("ERR,ID_RANGE");
            return;
        }
        pingServo(id);
        return;
    }
    if (strcmp(tokens[0], "SETID") == 0 && count == 3)
    {
        uint8_t oldId = 0;
        uint8_t newId = 0;
        if (!parseId(tokens[1], oldId) || !parseId(tokens[2], newId))
        {
            Serial.println("ERR,ID_RANGE");
            return;
        }
        changeServoId(oldId, newId);
        return;
    }
    Serial.println("ERR,FORMAT; send HELP");
}

void receiveSerialCommands()
{
    while (Serial.available() > 0)
    {
        const char input = static_cast<char>(Serial.read());
        if (input == '\n' && ignoreLineFeed)
        {
            ignoreLineFeed = false;
            continue;
        }
        ignoreLineFeed = false;

        if (input == '\r' || input == '\n')
        {
            if (input == '\r') ignoreLineFeed = true;
            if (discardCommand)
                Serial.println("ERR,COMMAND_TOO_LONG");
            else
            {
                commandBuffer[commandLength] = '\0';
                processCommand(commandBuffer);
            }
            commandLength = 0;
            discardCommand = false;
            continue;
        }

        if (discardCommand) continue;
        if (commandLength + 1 >= sizeof(commandBuffer))
        {
            discardCommand = true;
            continue;
        }
        commandBuffer[commandLength++] = input;
    }
}
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(ProjectConfig::SERVO_UART_BAUD, SERIAL_8N1,
                  ProjectConfig::SERVO_UART_RX_PIN, ProjectConfig::SERVO_UART_TX_PIN);
    smsSts.pSerial = &Serial1;
    delay(1000);
    Serial.println("READY,FTSERVO_ID_TOOL,baud=115200,servo_baud=1000000");
    printHelp();
}

void loop()
{
    receiveSerialCommands();
    delay(1);
}
