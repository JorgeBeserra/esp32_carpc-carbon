/*
 ESP32RET.ino

 Created: June 1, 2020
 Author: Collin Kidder

Copyright (c) 2014-2020 Collin Kidder, Michael Neuweiler

Permission is hereby granted, free of charge, to any person obtaining
a copy of this software and associated documentation files (the
"Software"), to deal in the Software without restriction, including
without limitation the rights to use, copy, modify, merge, publish,
distribute, sublicense, and/or sell copies of the Software, and to
permit persons to whom the Software is furnished to do so, subject to
the following conditions:

The above copyright notice and this permission notice shall be included
in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
#include "config.h"
#include <esp32_can.h>
#include <SPI.h>
#include <Preferences.h>
#include "ELM327_Emulator.h"
#include "SerialConsole.h"
#include "wifi_manager.h"
#include "gvret_comm.h"
#include "can_manager.h"
#include "lawicel.h"
#include "rtc_ds1307.h"
#include "tdf8530.h"

byte i = 0;

uint32_t lastFlushMicros = 0;

bool markToggle[6];
uint32_t lastMarkTrigger = 0;

EEPROMSettings settings;
SystemSettings SysSettings;
Preferences nvPrefs;
char deviceName[20];
char otaHost[40];
char otaFilename[100];

uint8_t espChipRevision;

ELM327Emu elmEmulator;

WiFiManager wifiManager;

GVRET_Comm_Handler serialGVRET; //gvret protocol over the serial to USB connection
GVRET_Comm_Handler wifiGVRET; //GVRET over the wifi telnet port
CANManager canManager; //keeps track of bus load and abstracts away some details of how things are done
LAWICELHandler lawicel;

SerialConsole console;

CAN_COMMON *canBuses[NUM_BUSES];

unsigned long lastSerialActivity = 0;
unsigned long startupTime = 0;

//initializes all the system EEPROM values. Chances are this should be broken out a bit but
//there is only one checksum check for all of them so it's simple to do it all here.
void loadSettings()
{
    Logger::console("Loading settings....");

    for (int i = 0; i < NUM_BUSES; i++) canBuses[i] = nullptr;

    nvPrefs.begin(PREF_NAME, false);

    settings.useBinarySerialComm = nvPrefs.getBool("binarycomm", false);
    settings.logLevel = nvPrefs.getUChar("loglevel", 1); //info
    settings.wifiMode = nvPrefs.getUChar("wifiMode", 1); //Wifi defaults to creating an AP
    
    settings.enableBT = nvPrefs.getBool("enable-bt", false);
    settings.enableLawicel = nvPrefs.getBool("enableLawicel", true);
    settings.systemType = 0; //nvPrefs.getUChar("systype", (espChipRevision > 2) ? 0 : 1); //0 = A0, 1 = EVTV ESP32

    if (settings.systemType == 0)
    {
        canBuses[0] = &CAN0;
        SysSettings.LED_CANTX = 26;
        SysSettings.LED_CANRX = 27;
        SysSettings.LED_LOGGING = 35;
        SysSettings.LED_CONNECTION_STATUS = 0;
        SysSettings.fancyLED = false;
        SysSettings.logToggle = false;
        SysSettings.txToggle = true;
        SysSettings.rxToggle = true;
        SysSettings.lawicelAutoPoll = false;
        SysSettings.lawicelMode = false;
        SysSettings.lawicellExtendedMode = false;
        SysSettings.lawicelTimestamping = false;
        SysSettings.numBuses = 1;
        SysSettings.isWifiActive = false;
        SysSettings.isWifiConnected = false;
        strcpy(deviceName, MACC_NAME);
        strcpy(otaHost, "");
        strcpy(otaFilename, "");
        pinMode(SysSettings.LED_CANTX, OUTPUT);
        pinMode(SysSettings.LED_CANRX, OUTPUT);
        digitalWrite(SysSettings.LED_CANTX, LOW);
        digitalWrite(SysSettings.LED_CANRX, LOW);
        delay(100);
        CAN0.setCANPins(GPIO_NUM_4, GPIO_NUM_5);     // use this for shield v1.3 and later
    }

    if (nvPrefs.getString("SSID", settings.SSID, 32) == 0)
    {
        //strcpy(settings.SSID, deviceName);
        strncpy(settings.SSID, "Sabidos", sizeof(settings.SSID) - 1);
        settings.SSID[sizeof(settings.SSID) - 1] = '\0';
   }

    if (nvPrefs.getString("wpa2Key", settings.WPA2Key, 64) == 0)
    {
        strcpy(settings.WPA2Key, "23Seb10STE5aNT");
    }
    if (nvPrefs.getString("btname", settings.btName, 32) == 0)
    {
        strncpy(settings.btName, "ELM327-", sizeof(settings.btName) - 1);
        settings.btName[sizeof(settings.btName) - 1] = '\0';
        strncat(settings.btName, deviceName, sizeof(settings.btName) - strlen(settings.btName) - 1);
    }

    char buff[80];
    for (int i = 0; i < SysSettings.numBuses; i++)
    {
        sprintf(buff, "can%ispeed", i);
        settings.canSettings[i].nomSpeed = nvPrefs.getUInt(buff, 500000);
        sprintf(buff, "can%i_en", i);
        settings.canSettings[i].enabled = nvPrefs.getBool(buff, (i < 2)?true:false);
        sprintf(buff, "can%i-listenonly", i);
        settings.canSettings[i].listenOnly = nvPrefs.getBool(buff, false);
        sprintf(buff, "can%i-fdspeed", i);
        settings.canSettings[i].fdSpeed = nvPrefs.getUInt(buff, 5000000);
        sprintf(buff, "can%i-fdmode", i);
        settings.canSettings[i].fdMode = nvPrefs.getBool(buff, false);
    }

    nvPrefs.end();

    Logger::setLoglevel((Logger::LogLevel)settings.logLevel);

    for (int rx = 0; rx < NUM_BUSES; rx++) SysSettings.lawicelBusReception[rx] = true; //default to showing messages on RX 
}

void setup()
{
    //delay(5000); //just for testing. Don't use in production

    espChipRevision = ESP.getChipRevision();

    Serial.begin(115200); //for production
    //Serial.begin(115200); //for testing

    rtc.begin();
    amp.begin(); // so verifica o TDF8530 no I2C; o amplificador continua desligado ate o comando AMP=

    pinMode(MOSFET_PIN, OUTPUT);
    digitalWrite(MOSFET_PIN, HIGH);  // Mantém Raspberry ligada inicialmente
    startupTime = millis();
    lastSerialActivity = millis();

    SysSettings.isWifiConnected = false;

    loadSettings();

    wifiManager.setup();
    
    Serial.println("");
    Serial.println("===================================");
    Serial.println("        MrDIY.ca CAN Shield        ");
    Serial.print("Version: ");
    Serial.println(CFG_VERSION); // mesma versão que o CI usa para publicar o release
    Serial.println("===================================");
    Serial.println("");
    Serial.print("Build number: ");
    Serial.println(CFG_BUILD_NUM);

    canManager.setup();
    SysSettings.lawicelMode = false;
    SysSettings.lawicelAutoPoll = false;
    SysSettings.lawicelTimestamping = false;
    SysSettings.lawicelPollCounter = 0;
    
    //elmEmulator.setup(); -> Limpar isso do código

    // Cria tarefa para ADC
    xTaskCreatePinnedToCore(
        adc_task,         // Função da tarefa
        "ADC Task",       // Nome
        4096,             // Tamanho da pilha (snprintf + String + I2C do RTC)
        NULL,             // Parâmetros
        1,                // Prioridade
        NULL,             // Handle
        1                 // Núcleo 1
    );
}
 
/*
Send a fake frame out USB and maybe to file to show where the mark was triggered at. The fake frame has bits 31 through 3
set which can never happen in reality since frames are either 11 or 29 bit IDs. So, this is a sign that it is a mark frame
and not a real frame. The bottom three bits specify which mark triggered.
*/
void sendMarkTriggered(int which)
{
    CAN_FRAME frame;
    frame.id = 0xFFFFFFF8ull + which;
    frame.extended = true;
    frame.length = 0;
    frame.rtr = 0;
    canManager.displayFrame(frame, 0);
}

/*
Loop executes as often as possible all the while interrupts fire in the background.
The serial comm protocol is as follows:
All commands start with 0xF1 this helps to synchronize if there were comm issues
Then the next byte specifies which command this is.
Then the command data bytes which are specific to the command
Lastly, there is a checksum byte just to be sure there are no missed or duped bytes
Any bytes between checksum and 0xF1 are thrown away

Yes, this should probably have been done more neatly but this way is likely to be the
fastest and safest with limited function calls
*/

// Solto por volta de 
// 2454
// 2453
// 2452

// volume +

// ADC Click: 3890
// ADC Click: 3891
// ADC Click: 3893
// ADC Click: 3890
// ADC Click: 3892
// ADC Click: 3896
// ADC Click: 3892
// ADC Click: 3892
// ADC Click: 3897
// ADC Click: 3892
// ADC Click: 3890
// ADC Click: 3892

//2025-07-30T17:09:32 - ADC Click: 3918
//2025-07-30T17:09:32 - ADC Click: 3919
//2025-07-30T17:09:32 - ADC Click: 3919
//2025-07-30T17:09:32 - ADC Click: 3919
//2025-07-30T17:09:32 - ADC Click: 3921

// volume -

// ADC Click: 4048
// ADC Click: 4047
// ADC Click: 4047
// ADC Click: 4047
// ADC Click: 4048
// ADC Click: 4047
// ADC Click: 4047
// ADC Click: 4050
// ADC Click: 4048
// ADC Click: 4040
// ADC Click: 4049
// ADC Click: 4047
// ADC Click: 4048
// ADC Click: 4047

//2025-07-30T17:09:34 - ADC Click: 4079
//2025-07-30T17:09:35 - ADC Click: 4075
//2025-07-30T17:09:35 - ADC Click: 4072
//2025-07-30T17:09:35 - ADC Click: 4075
//2025-07-30T17:09:36 - ADC Click: 4074
//2025-07-30T17:09:36 - ADC Click: 4073


// Proxima Musica

// ADC Click: 3668
// ADC Click: 3664
// ADC Click: 3670
// ADC Click: 3665
// ADC Click: 3668
// ADC Click: 3665

//2025-07-30T17:09:38 - ADC Click: 3695
//2025-07-30T17:09:38 - ADC Click: 3695
//2025-07-30T17:09:38 - ADC Click: 3696
//2025-07-30T17:09:38 - ADC Click: 3696
//2025-07-30T17:09:39 - ADC Click: 3701
//2025-07-30T17:09:39 - ADC Click: 3696



// musica anterior

// ADC Click: 3358
// ADC Click: 3358
// ADC Click: 3358
// ADC Click: 3358
// ADC Click: 3343
// ADC Click: 3364
// ADC Click: 3356
// ADC Click: 3358
// ADC Click: 3357
// ADC Click: 3358
// ADC Click: 3355


//2025-07-30T17:09:36 - ADC Click: 3389
//2025-07-30T17:09:36 - ADC Click: 3390
//2025-07-30T17:09:37 - ADC Click: 3391
//2025-07-30T17:09:37 - ADC Click: 3389
//2025-07-30T17:09:37 - ADC Click: 3388


// muta

// ADC Click: 4095
// ADC Click: 4095
// ADC Click: 4095
// ADC Click: 4095
// ADC Click: 4095
// ADC Click: 4095


//2025-07-30T17:09:40 - ADC Click: 4095
//2025-07-30T17:09:41 - ADC Click: 4095
//2025-07-30T17:09:41 - ADC Click: 4095
//2025-07-30T17:09:42 - ADC Click: 4095
//2025-07-30T17:09:42 - ADC Click: 4095
//2025-07-30T17:09:42 - ADC Click: 4095
//2025-07-30T17:09:43 - ADC Click: 4095



void adc_task(void *pvParameters) {
    static int ultimoValorADC = -1;       // Maior leitura durante o toque atual (identifica o botão)
    static uint32_t lastResistanceCheck = 0;
    static uint32_t pressStartTime = 0;   // Marca o início da pressão
    static bool isPressed = false;        // Estado do botão
    static bool holdSent = false;         // Já enviou "Hold" neste toque (então não é um click)
    static uint32_t lastHoldSent = 0;     // Última vez que "Hold" foi enviado
    const uint32_t HOLD_INTERVAL = 500000; // Intervalo de 500ms para "Hold"
    const uint32_t HOLD_THRESHOLD = 750000; // Acima de 750ms pressionado vira "Hold"

    while (1) {
        if (micros() - lastResistanceCheck > 100000) { // 100ms para maior responsividade
            lastResistanceCheck = micros();
            int valorADC = getAnalog(2); // GPIO 34 (ADC1_CHANNEL_2) estava funcionando antes
            //uint16_t valorADC = adc1_get_raw(ADC1_CHANNEL_0);
            
            // char buffer[32];
            // snprintf(buffer, sizeof(buffer), "ADC Bruto: %d\n", valorADC);
            // Serial.write(buffer);

            if (valorADC >= 2380 && valorADC <= 2490) { // Neutro (ajustado com base nos logs)
                if (isPressed) { // Botão foi solto
                    uint32_t pressDuration = micros() - pressStartTime;
                    if (pressDuration <= HOLD_THRESHOLD && !holdSent) { // Toque rápido
                        char buffer[64];
                        String now = rtc.nowString();
                        snprintf(buffer, sizeof(buffer), "%s - ADC Click: %d\n", now.c_str(), ultimoValorADC);
                        Serial.write(buffer);
                    }
                    isPressed = false;
                }
            } else if (valorADC > 2490) { // Acima da faixa neutra = botão pressionado
                if (!isPressed) { // Botão recém-pressionado
                    pressStartTime = micros();
                    isPressed = true;
                    holdSent = false;
                    ultimoValorADC = valorADC;
                } else { // Botão já está pressionado
                    // A leitura pode cair no meio da transição ao apertar/soltar. Como todos os
                    // botões ficam acima do neutro, o maior valor lido é o do botão.
                    if (valorADC > ultimoValorADC) ultimoValorADC = valorADC;

                    uint32_t pressDuration = micros() - pressStartTime;
                    if (pressDuration > HOLD_THRESHOLD) { // pressão mantida
                        if (!holdSent || (micros() - lastHoldSent >= HOLD_INTERVAL)) { // Envia a cada 500ms
                            char buffer[64];
                            String now = rtc.nowString();
                            snprintf(buffer, sizeof(buffer), "%s - ADC Hold: %d\n", now.c_str(), ultimoValorADC);
                            Serial.write(buffer);
                            lastHoldSent = micros();
                            holdSent = true;
                        }
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10)); // Cede controle ao FreeRTOS
    }
}

void loop()
{
    //uint32_t temp32;    
    bool isConnected = false;
    int serialCnt;
    uint8_t in_byte;

    /*if (Serial)*/ isConnected = true;

    if (SysSettings.lawicelPollCounter > 0) SysSettings.lawicelPollCounter--;
    //}

    canManager.loop();
    /*if (!settings.enableBT)*/ 
    /* wifiManager.loop(); */

        // Valor ADC
        // if (micros() - lastResistanceCheck > 500000) { // Medir a cada 1 segundo
        //     lastResistanceCheck = micros();
            
        //     int valorADC = getAnalog(2); // Lê GPIO 34
        //     if (valorADC != ultimoValorADC) { // Só faz log se o valor mudou
        //         Logger::info("Valor ADC bruto 1: %i", valorADC); // Depuração do ADC
        //         ultimoValorADC = valorADC; // Atualiza o último valor lido
        //     }
        // }

    size_t wifiLength = wifiGVRET.numAvailableBytes();
    size_t serialLength = serialGVRET.numAvailableBytes();
    size_t maxLength = (wifiLength>serialLength) ? wifiLength : serialLength;

    //If the max time has passed or the buffer is almost filled then send buffered data out
    if ((micros() - lastFlushMicros > SER_BUFF_FLUSH_INTERVAL) || (maxLength > (WIFI_BUFF_SIZE - 40)) ) 
    {
        lastFlushMicros = micros();
        if (serialLength > 0) 
        {
            Serial.write(serialGVRET.getBufferedBytes(), serialLength);
            serialGVRET.clearBufferedBytes();
        }
        if (wifiLength > 0)
        {
            wifiManager.sendBufferedData();
        }
    }

    serialCnt = 0;
    while ( (Serial.available() > 0) && serialCnt < 128 )
    {
        serialCnt++;
        in_byte = Serial.read();
        serialGVRET.processIncomingByte(in_byte);
        lastSerialActivity = millis();
    }

    elmEmulator.loop();

    // canManager.loop() ja cede 1ms. Um atraso longo aqui faz a fila de RX do CAN (64 frames)
    // transbordar em barramentos movimentados e perder mensagens.
    vTaskDelay(pdMS_TO_TICKS(2)); // Cede controle ao FreeRTOS no loop principal
}
