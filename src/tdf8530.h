#ifndef TDF8530_H
#define TDF8530_H

#include <Arduino.h>

// Amplificador classe D de 4 canais TDF8530 (NXP) em modo I2C, ligado como na folha 4 do esquema:
// R_ADS = 6,8 k e R_MOD = 0 ohm => endereco de escrita 0x40 (0x20 no formato de 7 bits do Wire).
// EN tem pull-up fixo; DIAG (coletor aberto) vai ao GPIO AMP_DIAG_PIN.
#define AMP_DIAG_PIN 35
#define AMP_I2C_ADDR 0x20

enum AmpMode : uint8_t { AMP_OFF = 0, AMP_MUTE = 1, AMP_ON = 2 };

struct AmpDiag {
    uint8_t db[4];         // DB1..DB4 como lidos (bits de falha ficam travados ate a leitura)
    bool diagPinLow;       // pino DIAG em nivel baixo agora
};

class TDF8530 {
public:
    bool begin();                           // so verifica se o CI responde; nao liga o amplificador
    bool setMode(AmpMode mode);             // OFF = standby, MUTE, ON = operando
    AmpMode mode() const { return _mode; }
    bool readDiag(AmpDiag &d);              // le DB1..DB4 (duas leituras: a primeira zera os bits travados)
    String describe(const AmpDiag &d);      // texto legivel com as falhas encontradas
    bool present() const { return _present; }
private:
    bool writeIB(uint8_t ib1, uint8_t ib2, uint8_t ib3, uint8_t ib4);
    bool readDB(uint8_t db[4]);
    bool _present = false;
    AmpMode _mode = AMP_OFF;
};

extern TDF8530 amp;

#endif // TDF8530_H
