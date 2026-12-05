#include "tdf8530.h"
#include "i2c_bus.h"

TDF8530 amp;

// Bytes de instrucao (datasheet, Tabela 9). Reservados em zero; apos o reset tudo vale 0.
//  IB1[D0] = 1  sai do Standby (Mute ou Operando)
//  IB2[D0] = 1  todos os canais em Mute; 0 = todos operando
static const uint32_t STANDBY_TO_MUTE_MS = 130; // td(stb-mute) = 125 ms tipico, com diagnostico de partida

bool TDF8530::writeIB(uint8_t ib1, uint8_t ib2, uint8_t ib3, uint8_t ib4) {
    if (!i2cLock()) return false;
    Wire.beginTransmission(AMP_I2C_ADDR);
    Wire.write(ib1);
    Wire.write(ib2);
    Wire.write(ib3);
    Wire.write(ib4);
    bool ok = (Wire.endTransmission() == 0);
    i2cUnlock();
    return ok;
}

bool TDF8530::readDB(uint8_t db[4]) {
    if (!i2cLock()) return false;
    bool ok = (Wire.requestFrom((uint8_t)AMP_I2C_ADDR, (uint8_t)4) == 4);
    if (ok) {
        for (int i = 0; i < 4; i++) db[i] = Wire.read();
    }
    i2cUnlock();
    return ok;
}

bool TDF8530::begin() {
    pinMode(AMP_DIAG_PIN, INPUT); // GPIO35 e so entrada; o pull-up de 10 k esta na placa
    i2cBusInit();
    if (!i2cLock()) return false;
    Wire.beginTransmission(AMP_I2C_ADDR);
    _present = (Wire.endTransmission() == 0);
    i2cUnlock();
    _mode = AMP_OFF;
    return _present;
}

bool TDF8530::setMode(AmpMode m) {
    bool ok = false;
    switch (m) {
    case AMP_OFF:
        // primeiro mute (sem estalo), depois Standby
        if (_mode == AMP_ON) {
            writeIB(0x01, 0x01, 0x00, 0x00);
            delay(20);
        }
        ok = writeIB(0x00, 0x00, 0x00, 0x00);
        break;
    case AMP_MUTE:
        ok = writeIB(0x01, 0x01, 0x00, 0x00);
        if (ok && _mode == AMP_OFF) delay(STANDBY_TO_MUTE_MS);
        break;
    case AMP_ON:
        if (_mode == AMP_OFF) {
            ok = writeIB(0x01, 0x01, 0x00, 0x00);
            if (!ok) return false;
            delay(STANDBY_TO_MUTE_MS);
        }
        ok = writeIB(0x01, 0x00, 0x00, 0x00);
        break;
    }
    if (ok) _mode = m;
    return ok;
}

bool TDF8530::readDiag(AmpDiag &d) {
    uint8_t tmp[4];
    d.diagPinLow = (digitalRead(AMP_DIAG_PIN) == LOW);
    if (!readDB(tmp)) return false;      // descarta a primeira: pode ser antiga (travada)
    delay(5);
    return readDB(d.db);
}

String TDF8530::describe(const AmpDiag &d) {
    String s;
    // DB1[D7] = 1: todos os bits de instrucao estao em zero (apos reset)
    if (d.db[0] & 0x80) s += "reset/standby(IB=0) ";
    if (d.db[0] & 0x20) s += "sobretensao ";
    if (d.db[1] & 0x20) s += "subtensao ";
    if (d.db[1] & 0x80) s += "PROTECAO-TERMICA ";
    else if (d.db[1] & 0x40) s += "pre-aviso-termico ";
    if (d.db[2] & 0x04) s += "falha-clock ";
    for (int c = 0; c < 4; c++) {
        uint8_t b = d.db[c];
        String f;
        if (b & 0x01) f += " curto-GND";
        if (b & 0x02) f += " curto-VP";
        if (b & 0x08) f += " carga-em-curto";
        if (b & 0x10) f += " carga-aberta";
        if (c == 0 && (b & 0x04)) f += " offset";
        if (f.length()) s += "[canal " + String(c + 1) + ":" + f + " ] ";
    }
    if (!s.length()) s = "sem falhas";
    return s;
}
