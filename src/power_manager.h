/*
 * power_manager.h
 *
 * Liga e desliga a energia do Raspberry e do amplificador (rele no GPIO19) conforme
 * o estado do carro, com desligamento limpo do Raspberry.
 *
 * O estado vem da mensagem CAN 0x3B3, byte 0 (Ford Ka 2019):
 *   bit 0x04  carro destravado (0x10 travado, 0x14 destravado)
 *   bit 0x40  ignicao ligada
 *   bit 0x20  dando partida
 * Com o carro travado o Ka acorda a rede sozinho de vez em quando, mas a 0x3B3 continua
 * dizendo "travado", entao essas rajadas nao religam nada.
 *
 * Desligamento (com a ignicao desligada):
 *   travado                        -> pede o desligamento lockedShutdownMs depois de travar
 *   destravado e parado            -> pede o desligamento idleShutdownMs depois
 *   (estado desconhecido = travado)
 *   warningMs antes                -> "ShutdownForInactivity" (aviso no Kodi)
 *   na hora                        -> "ShuttingDown" (repetido a cada repeatMs)
 *   Raspberry responde SHUTDOWN=1 e desliga o sistema
 *   piHaltMs depois                -> rele desligado (Raspberry + amplificador) e o ESP32 dorme
 *
 * Religa ao destravar o carro ou ao ligar a ignicao. Ficar destravado nao religa: depois
 * de desligar por "destravado e parado" so religa com a ignicao ou travando e destravando.
 *
 * Se o carro for destravado ou ligado antes do "ShuttingDown" ser confirmado, o
 * desligamento e cancelado ("ShutdownCanceled"). Depois da confirmacao o Raspberry ja esta
 * desligando: o rele desliga por minOffMs e liga de novo, para ele reiniciar.
 * Sem resposta do Raspberry por noAckCutMs depois do "ShuttingDown", o rele e desligado
 * mesmo assim, para nao descarregar a bateria.
 *
 * Nao depende do Arduino, para poder ser testado no PC (test/power_manager_host_test.cpp).
 */
#pragma once
#include <stdint.h>

struct PowerConfig {
    uint32_t startupMs;         // apos ligar o rele, nao desliga durante esse tempo
    uint32_t lockedShutdownMs;  // travado: tempo ate pedir o desligamento
    uint32_t idleShutdownMs;    // destravado com a ignicao desligada: tempo ate pedir o desligamento
    uint32_t warningMs;         // aviso enviado esse tempo antes do desligamento
    uint32_t repeatMs;          // repete o "ShuttingDown" ate o Raspberry responder
    uint32_t noAckCutMs;        // sem resposta do Raspberry: corta o rele depois desse tempo
    uint32_t piHaltMs;          // tempo para o Raspberry terminar de desligar
    uint32_t minOffMs;          // tempo minimo com o rele desligado
    uint32_t ignitionHoldMs;    // ignicao conta como ligada ate esse tempo sem 0x3B3 com ignicao
};

enum PowerAction : uint32_t {
    PA_NONE          = 0,
    PA_SEND_WARNING  = 1 << 0,  // "ShutdownForInactivity"
    PA_SEND_SHUTDOWN = 1 << 1,  // "ShuttingDown"
    PA_SEND_CANCELED = 1 << 2,  // "ShutdownCanceled"
    PA_RELAY_ON      = 1 << 3,
    PA_RELAY_OFF     = 1 << 4,
    PA_SLEEP         = 1 << 5,  // pode entrar em light sleep (acorda com o CAN)
};

// O que mudou no carro (retorno de keyState, para log)
enum KeyEvent : uint8_t {
    KE_NONE = 0,
    KE_LOCKED,
    KE_UNLOCKED,
    KE_IGNITION_ON,
};

enum class PowerState : uint8_t {
    Active,        // rele ligado
    Warned,        // aviso enviado
    ShutdownSent,  // "ShuttingDown" enviado, esperando o Raspberry
    PiHalting,     // Raspberry confirmou e esta desligando
    Off,           // rele desligado
};

class PowerManager {
public:
    static const uint8_t KEY_UNLOCKED = 0x04;
    static const uint8_t KEY_IGNITION = 0x40 | 0x20;

    explicit PowerManager(const PowerConfig &cfg) : cfg(cfg) {}

    // Chamar no setup, com o rele ja ligado
    void begin(uint32_t now) {
        st = PowerState::Active;
        idleSince = now;
        startupAt = now;
        lastFrameAt = now - 60000;
        wakePending = false;
        wakeEvent = false;
        lockKnown = false;
        unlocked = false;
        candRun = 0;
        ignRun = 0;
        ignSeen = false;
    }

    // Byte 0 de cada frame 0x3B3. Precisa de 2 frames seguidos iguais para valer.
    KeyEvent keyState(uint32_t now, uint8_t b0) {
        KeyEvent ev = KE_NONE;
        if (b0 & KEY_IGNITION) {
            if (ignRun < 255) ignRun++;
            if (ignRun >= 2) {
                if (!ignitionOn(now)) ev = KE_IGNITION_ON;
                ignSeen = true;
                lastIgnAt = now;
                wakeEvent = true;
            }
        } else {
            ignRun = 0;
        }

        bool unl = (b0 & KEY_UNLOCKED) != 0;
        if (candRun > 0 && unl == candUnlocked) {
            if (candRun < 255) candRun++;
        } else {
            candUnlocked = unl;
            candRun = 1;
        }
        if (candRun >= 2 && (!lockKnown || unlocked != unl)) {
            bool wasKnown = lockKnown;
            lockKnown = true;
            unlocked = unl;
            idleSince = now;                       // conta de novo a partir de travar/destravar
            // Travou com o aviso na tela: o aviso vem de novo no novo prazo.
            // Destravou: o update() cancela o aviso.
            if (st == PowerState::Warned && !unl) st = PowerState::Active;
            if (unl && wasKnown) wakeEvent = true;  // destravou
            if (ev == KE_NONE) ev = unl ? KE_UNLOCKED : KE_LOCKED;
        }
        return ev;
    }

    // Raspberry confirmou o desligamento (comando SHUTDOWN=1)
    void piShutdownAck(uint32_t now) {
        if (st == PowerState::Off || st == PowerState::PiHalting) return;
        st = PowerState::PiHalting;
        stateAt = now;
        wakePending = false;
        wakeEvent = false;
    }

    // Teste (comando POWERTEST=1): vai direto para "desligado" sem pedir nada ao Raspberry.
    // O firmware nao mexe no rele nesse modo; serve para conferir quando o ESP32 religaria.
    void forceOff(uint32_t now) {
        st = PowerState::Off;
        stateAt = now;
        wakePending = false;
        wakeEvent = false;
    }

    // Bytes recebidos do Raspberry (ex.: SavvyCAN conectado): adia o desligamento
    // enquanto ele ainda nao foi pedido.
    uint32_t hostActivity(uint32_t now) {
        if (st == PowerState::Active) {
            idleSince = now;
            return PA_NONE;
        }
        if (st == PowerState::Warned) {
            idleSince = now;
            st = PowerState::Active;
            return PA_SEND_CANCELED;
        }
        return PA_NONE;
    }

    // frames: quantos frames CAN chegaram desde a ultima chamada
    uint32_t update(uint32_t now, uint32_t frames) {
        if (frames) lastFrameAt = now;
        bool ign = ignitionOn(now);
        bool wake = wakeEvent || ign;
        wakeEvent = false;

        uint32_t a = PA_NONE;
        switch (st) {
        case PowerState::Active:
        case PowerState::Warned: {
            if (wake || now - startupAt < cfg.startupMs) {
                idleSince = now;
                if (st == PowerState::Warned) a |= PA_SEND_CANCELED;
                st = PowerState::Active;
                break;
            }
            uint32_t limit = (lockKnown && unlocked) ? cfg.idleShutdownMs : cfg.lockedShutdownMs;
            uint32_t idle = now - idleSince;
            if (idle >= limit) {
                st = PowerState::ShutdownSent;
                stateAt = now;
                lastRepeat = now;
                a |= PA_SEND_SHUTDOWN;
            } else if (st == PowerState::Active && idle + cfg.warningMs >= limit) {
                st = PowerState::Warned;
                a |= PA_SEND_WARNING;
            }
            break;
        }

        case PowerState::ShutdownSent:
            if (wake) {
                idleSince = now;
                st = PowerState::Active;
                a |= PA_SEND_CANCELED;
            } else if (now - stateAt >= cfg.noAckCutMs) {
                a |= turnOff(now);
            } else if (now - lastRepeat >= cfg.repeatMs) {
                lastRepeat = now;
                a |= PA_SEND_SHUTDOWN;
            }
            break;

        case PowerState::PiHalting:
            if (wake) wakePending = true;  // nao da para cancelar: religa depois
            if (now - stateAt >= cfg.piHaltMs) a |= turnOff(now);
            break;

        case PowerState::Off:
            if (wake) wakePending = true;
            if (wakePending) {
                if (now - stateAt >= cfg.minOffMs) {
                    st = PowerState::Active;
                    wakePending = false;
                    idleSince = now;
                    startupAt = now;
                    a |= PA_RELAY_ON;
                }
            } else if (now - stateAt >= cfg.minOffMs && now - lastFrameAt >= 2000) {
                a |= PA_SLEEP;  // so dorme com o CAN quieto ha 2 s
            }
            break;
        }
        return a;
    }

    // Depois de acordar: fica acordado ao menos 2 s escutando o CAN
    void wokeUp(uint32_t now) { lastFrameAt = now; }

    PowerState state() const { return st; }
    bool relayOn() const { return st != PowerState::Off; }
    bool isUnlocked() const { return lockKnown && unlocked; }

private:
    bool ignitionOn(uint32_t now) const { return ignSeen && now - lastIgnAt < cfg.ignitionHoldMs; }

    uint32_t turnOff(uint32_t now) {
        st = PowerState::Off;
        stateAt = now;
        return PA_RELAY_OFF;
    }

    PowerConfig cfg;
    PowerState st = PowerState::Active;
    uint32_t idleSince = 0;
    uint32_t startupAt = 0;
    uint32_t stateAt = 0;
    uint32_t lastRepeat = 0;
    uint32_t lastFrameAt = 0;
    uint32_t lastIgnAt = 0;
    bool wakePending = false;
    bool wakeEvent = false;
    bool lockKnown = false;
    bool unlocked = false;
    bool candUnlocked = false;
    uint8_t candRun = 0;
    uint8_t ignRun = 0;
    bool ignSeen = false;
};
