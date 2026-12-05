#include <Arduino.h>
#include "can_manager.h"
#include "esp32_can.h"
#include "config.h"
#include "SerialConsole.h"
#include "gvret_comm.h"
#include "lawicel.h"
#include "ELM327_Emulator.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "driver/gpio.h"
#include "power_manager.h"

unsigned long lastCANActivity = 0;
extern unsigned long lastSerialActivity;
extern unsigned long startupTime;

static PowerManager power({STARTUP_DELAY, LOCKED_SHUTDOWN, IDLE_SHUTDOWN, SHUTDOWN_WARNING,
                           SHUTDOWN_REPEAT, SHUTDOWN_NO_ACK_CUT, PI_HALT_TIME, RELAY_MIN_OFF,
                           IGNITION_HOLD});
static bool powerStarted = false;
static bool piShutdownAckPending = false;  // SHUTDOWN=1 recebido do Raspberry
static bool powerTestPending = false;      // POWERTEST=1 recebido
static bool powerTestMode = false;         // teste: nao mexe no rele
static unsigned long lastSeenSerialActivity = 0;

#define SLEEP_TIMER_WAKE_US (30ULL * 1000000ULL) // acorda a cada 30 s para conferir o CAN

static void setMosfet(bool state)
{
    if (powerTestMode) return;
    gpio_hold_dis((gpio_num_t)MOSFET_PIN);
    digitalWrite(MOSFET_PIN, state ? HIGH : LOW);
}

void powerPiShutdownAck()
{
    piShutdownAckPending = true;
}

void powerTest()
{
    powerTestPending = true;
}

// Light sleep ate o CAN voltar (ou o timer). O rele fica como esta (pino travado).
// O driver TWAI continua instalado (parar e reinstalar o driver aqui travava o ESP32
// ao acordar). Retorna true se acordou pelo pino RX do CAN.
static bool enterLightSleep()
{
    Serial.println("Entering sleep mode...");
    Serial.flush(); // garante que a mensagem saia antes de parar os clocks
    gpio_hold_en((gpio_num_t)MOSFET_PIN);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_UART); // Evita acordar pela serial
    // O RX do CAN fica em nivel alto (recessivo) com o barramento parado e vai a
    // nivel baixo (dominante) quando ha trafego: acorda em nivel 0.
    esp_sleep_enable_ext0_wakeup((gpio_num_t)CAN_INT_PIN, 0);
    esp_sleep_enable_timer_wakeup(SLEEP_TIMER_WAKE_US);
    esp_light_sleep_start(); // ESP32 dorme
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    // ext0 deixa o pino no dominio RTC; devolve para o GPIO digital (RX do TWAI)
    rtc_gpio_deinit((gpio_num_t)CAN_INT_PIN);
    gpio_hold_dis((gpio_num_t)MOSFET_PIN);
    bool byCan = (cause == ESP_SLEEP_WAKEUP_EXT0);
    Serial.println(byCan ? "Woke from sleep (CAN)" : "Woke from sleep (timer)");
    return byCan;
}

// Lista de IDs a filtrar apenas na serial
const uint32_t SERIAL_FILTERED_IDS[] = {0x3B3, 0x3AA, 0x202};
const int NUM_SERIAL_FILTERED_IDS = sizeof(SERIAL_FILTERED_IDS) / sizeof(SERIAL_FILTERED_IDS[0]);
// CANALL=1 no console: manda todos os IDs para a serial (para descobrir mensagens novas).
// Nao fica salvo: volta ao filtro ao reiniciar.
static bool serialAllIds = false;

void setSerialAllIds(bool all)
{
    serialAllIds = all;
}

CANManager::CANManager()
{

}

void CANManager::setup()
{
    for (int i = 0; i < SysSettings.numBuses; i++)
    {
        if (!canBuses[i]) continue;

        if (settings.canSettings[i].enabled)
        {
            canBuses[i]->enable();
            if ((settings.canSettings[i].fdMode == 0) || !canBuses[i]->supportsFDMode())
            {
                canBuses[i]->begin(settings.canSettings[i].nomSpeed, 255);
                Serial.printf("CAN%u Speed: %u\n", i, settings.canSettings[i].nomSpeed);
                if ( (i == 0) && (settings.systemType == 2) )
                {
                  digitalWrite(SW_EN, HIGH); //MUST be HIGH to use CAN0 channel
                  Serial.println("Enabling SWCAN Mode");
                }
                if ( (i == 1) && (settings.systemType == 2) )
                {
                  digitalWrite(SW_EN, LOW); //MUST be LOW to use CAN1 channel
                  Serial.println("Enabling CAN1 will force CAN0 off.");
                }
            }
            else
            {
                canBuses[i]->beginFD(settings.canSettings[i].nomSpeed, settings.canSettings[i].fdSpeed);
                Serial.printf("Enabled CAN1 In FD Mode With Nominal Speed %u and Data Speed %u", 
                                settings.canSettings[i].nomSpeed, settings.canSettings[i].fdSpeed);
            }

            if (settings.canSettings[i].listenOnly) 
            {
                canBuses[i]->setListenOnlyMode(true);
            }
            else
            {
                canBuses[i]->setListenOnlyMode(false);
            }
            canBuses[i]->watchFor();
        } 
        else
        {
            canBuses[i]->disable();
        }

        lastCANActivity = millis();
    }

    if (settings.systemType == 2) //Macchina 5-CAN Board
    {
        uint8_t stdbymode;
        //need to set all MCP2517FD modules to use GPIO0 as XSTBY to control transceivers
        for (int i = 1; i < 5; i++)
        {
            MCP2517FD *can = (MCP2517FD *)canBuses[i];
            if (!can) continue;
            stdbymode = can->Read8(0xE04);
            stdbymode |= 0x40; // Set bit 6 to enable XSTBY mode
            can->Write8(0xE04, stdbymode);
            stdbymode = can->Read8(0xE04);
            stdbymode &= 0xFE; // clear low bit so GPIO0 is output
            can->Write8(0xE04, stdbymode);
        }
    }

    for (int j = 0; j < NUM_BUSES; j++)
    {
        busLoad[j].bitsPerQuarter = settings.canSettings[j].nomSpeed / 4;
        busLoad[j].bitsSoFar = 0;
        busLoad[j].busloadPercentage = 0;
        if (busLoad[j].bitsPerQuarter == 0) busLoad[j].bitsPerQuarter = 125000;
    }

    busLoadTimer = millis();

    // Pull-up mantem o RX em nivel recessivo (alto) se o transceiver estiver desconectado.
    // Nao usar attachInterrupt aqui: este e o pino RX do CAN e geraria uma interrupcao por bit.
    // O despertar do light sleep e feito via ext0 em CANManager::loop().
    pinMode(CAN_INT_PIN, INPUT_PULLUP);
}

void CANManager::addBits(int offset, CAN_FRAME &frame)
{
    if (offset < 0 || offset >= NUM_BUSES) return;
    busLoad[offset].bitsSoFar += 41 + (frame.length * 9);
    if (frame.extended) busLoad[offset].bitsSoFar += 18;
}

void CANManager::addBits(int offset, CAN_FRAME_FD &frame)
{
    if (offset < 0 || offset >= NUM_BUSES) return;
    busLoad[offset].bitsSoFar += 41 + (frame.length * 9);
    if (frame.extended) busLoad[offset].bitsSoFar += 18;
}

void CANManager::sendFrame(CAN_COMMON *bus, CAN_FRAME &frame)
{
    int whichBus = 0;
    if (!bus) return; // barramento inexistente neste hardware
    for (int i = 0; i < NUM_BUSES; i++) if (canBuses[i] == bus) whichBus = i;
    bus->sendFrame(frame);
    addBits(whichBus, frame);
}

void CANManager::sendFrame(CAN_COMMON *bus, CAN_FRAME_FD &frame)
{
    int whichBus = 0;
    if (!bus) return; // barramento inexistente neste hardware
    for (int i = 0; i < NUM_BUSES; i++) if (canBuses[i] == bus) whichBus = i;
    bus->sendFrameFD(frame);
    addBits(whichBus, frame);
}


void CANManager::displayFrame(CAN_FRAME &frame, int whichBus)
{
    if (settings.enableLawicel && SysSettings.lawicelMode) 
    {
        lawicel.sendFrameToBuffer(frame, whichBus);
    } 
    else 
    {
        if (SysSettings.isWifiActive) wifiGVRET.sendFrameToBuffer(frame, whichBus);
        else 
        {
            // Aplica filtro apenas para serial
            bool shouldSendToSerial = serialAllIds;
            for (int j = 0; j < NUM_SERIAL_FILTERED_IDS; j++) {
                if (frame.id == SERIAL_FILTERED_IDS[j]) {
                    shouldSendToSerial = true;
                    break;
                }
            }
            if (shouldSendToSerial) {
                serialGVRET.sendFrameToBuffer(frame, whichBus);
            }
        }
    }
}

void CANManager::displayFrame(CAN_FRAME_FD &frame, int whichBus)
{
    if (settings.enableLawicel && SysSettings.lawicelMode) 
    {
        //lawicel.sendFrameToBuffer(frame, whichBus);
    } 
    else 
    {
        if (SysSettings.isWifiActive) wifiGVRET.sendFrameToBuffer(frame, whichBus);
        else 
        {
            // Aplica filtro apenas para serial
            bool shouldSendToSerial = serialAllIds;
            for (int j = 0; j < NUM_SERIAL_FILTERED_IDS; j++) {
                if (frame.id == SERIAL_FILTERED_IDS[j]) {
                    shouldSendToSerial = true;
                    break;
                }
            }
            if (shouldSendToSerial) {
                serialGVRET.sendFrameToBuffer(frame, whichBus);
            }
        }
    }
}

void CANManager::loop()
{

    CAN_FRAME incoming;
    CAN_FRAME_FD inFD;
    size_t wifiLength = wifiGVRET.numAvailableBytes();
    size_t serialLength = serialGVRET.numAvailableBytes();
    size_t maxLength = (wifiLength > serialLength) ? wifiLength : serialLength;

    bool canActive = false;  // Variável para detectar atividade CAN

    // Calcula carga do barramento a cada 250ms
    if (millis() - busLoadTimer > 250) {
        busLoadTimer = millis();
        if (busLoad[0].bitsPerQuarter == 0) busLoad[0].bitsPerQuarter = 125000; // evita divisao por zero
        busLoad[0].busloadPercentage = ((busLoad[0].busloadPercentage * 3) + (((busLoad[0].bitsSoFar * 1000) / busLoad[0].bitsPerQuarter) / 10)) / 4;
        //Force busload percentage to be at least 1% if any traffic exists at all. This forces the LED to light up for any traffic.
        if (busLoad[0].busloadPercentage == 0 && busLoad[0].bitsSoFar > 0) busLoad[0].busloadPercentage = 1;
        busLoad[0].bitsPerQuarter = settings.canSettings[0].nomSpeed / 4;
        if (busLoad[0].bitsPerQuarter == 0) busLoad[0].bitsPerQuarter = 125000;
        busLoad[0].bitsSoFar = 0;
        if(busLoad[0].busloadPercentage > busLoad[1].busloadPercentage){
            //updateBusloadLED(busLoad[0].busloadPercentage);
        } else{
            //updateBusloadLED(busLoad[1].busloadPercentage);
        }
    }

    // Limita o número de mensagens processadas por iteração
    const int MAX_MESSAGES_PER_LOOP = 64; // Ajustável (tamanho da fila de RX da lib)
    int messagesProcessed = 0;

    for (int i = 0; i < SysSettings.numBuses; i++)
    {
        if (!canBuses[i] || !settings.canSettings[i].enabled) continue;

        while (canBuses[i]->available() > 0 && maxLength < (WIFI_BUFF_SIZE - 80) && messagesProcessed < MAX_MESSAGES_PER_LOOP)
        {
            if (settings.canSettings[i].fdMode == 0)
            {
                canBuses[i]->read(incoming);
                addBits(i, incoming);
                if (incoming.id == KEY_STATE_CAN_ID && incoming.length >= 1) {
                    switch (power.keyState(millis(), incoming.data.uint8[0])) {
                    case KE_LOCKED: Logger::console("Car: travado"); break;
                    case KE_UNLOCKED: Logger::console("Car: destravado"); break;
                    case KE_IGNITION_ON: Logger::console("Car: ignicao ligada"); break;
                    default: break;
                    }
                }
                // O ELM precisa do ID original: sendFrameToBuffer pode alterar o frame
                if ( (incoming.id > 0x7DF && incoming.id < 0x7F0) || elmEmulator.getMonitorMode() ) elmEmulator.processCANReply(incoming);
                displayFrame(incoming, i);
            }
            else
            {
                canBuses[i]->readFD(inFD);
                addBits(i, inFD);
                displayFrame(inFD, i);
            }

            wifiLength = wifiGVRET.numAvailableBytes();
            serialLength = serialGVRET.numAvailableBytes();
            maxLength = (wifiLength > serialLength) ? wifiLength:serialLength;

            canActive = true;  // Se há mensagens, a rede está ativa
            messagesProcessed++;
        }

        // Cede controle após processar algumas mensagens
        if (messagesProcessed >= MAX_MESSAGES_PER_LOOP) break;
    }

    // Energia do Raspberry e do amplificador (ver src/power_manager.h)
    unsigned long now = millis();
    if (!powerStarted) {
        power.begin(now);
        powerStarted = true;
    }
    uint32_t actions = PA_NONE;
    if (canActive) lastCANActivity = now;
    if (powerTestPending) {
        powerTestPending = false;
        powerTestMode = true;
        power.forceOff(now);
        Logger::console("PowerTest: rele mantido ligado, esperando destravar ou ligar o carro");
    }
    if (piShutdownAckPending) {
        piShutdownAckPending = false;
        power.piShutdownAck(now);
        Logger::console("ShutdownAck");
    } else if (lastSerialActivity != lastSeenSerialActivity) {
        actions |= power.hostActivity(now);
    }
    lastSeenSerialActivity = lastSerialActivity;
    actions |= power.update(now, (uint32_t)messagesProcessed);

    if (actions & PA_SEND_CANCELED) Logger::console("ShutdownCanceled");
    if (actions & PA_SEND_WARNING) Logger::console("ShutdownForInactivity");
    if (actions & PA_SEND_SHUTDOWN) Logger::console("ShuttingDown");
    if (actions & PA_RELAY_OFF) {
        Logger::console("PowerOff");
        setMosfet(false);
    }
    if (actions & PA_RELAY_ON) {
        setMosfet(true);
        Logger::console(powerTestMode ? "PowerOn (teste: carro destravado/ligado)" : "PowerOn");
        powerTestMode = false;
    }
    if (actions & PA_SLEEP) {
        // Acordou (CAN ou timer): fica acordado escutando; so religa o rele se o carro
        // for destravado ou a ignicao ligada (0x3B3).
        enterLightSleep();
        power.wokeUp(millis());
    }

    // Cede controle ao FreeRTOS ao final de cada iteração
    vTaskDelay(pdMS_TO_TICKS(1)); // 1ms para garantir estabilidade
}
