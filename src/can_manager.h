/*
 * can_manager.h
 */

#pragma once
#include "config.h"

typedef struct {
    uint32_t bitsPerQuarter;
    uint32_t bitsSoFar;
    uint8_t busloadPercentage;
} BUSLOAD;

// Raspberry confirmou o desligamento (comando SHUTDOWN=1 do console)
void powerPiShutdownAck();
// Teste do acordar pelo CAN sem desligar o rele (comando POWERTEST=1)
void powerTest();
// CANALL=1: todos os IDs na serial; CANALL=0: so os IDs filtrados
void setSerialAllIds(bool all);

class CAN_COMMON;
class CAN_FRAME;
class CAN_FRAME_FD;

class CANManager
{
public:
    CANManager();
    void addBits(int offset, CAN_FRAME &frame);
    void addBits(int offset, CAN_FRAME_FD &frame);    
    void sendFrame(CAN_COMMON *bus, CAN_FRAME &frame);
    void sendFrame(CAN_COMMON *bus, CAN_FRAME_FD &frame);
    void displayFrame(CAN_FRAME &frame, int whichBus);
    void displayFrame(CAN_FRAME_FD &frame, int whichBus);
    void loop();
    void setup();

private:
    BUSLOAD busLoad[NUM_BUSES];
    uint32_t busLoadTimer;
};
