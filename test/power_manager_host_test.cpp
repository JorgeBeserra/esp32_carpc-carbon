// Testes do src/power_manager.h no PC (nao entra no build do ESP32).
//   g++ -std=c++17 -I src test/power_manager_host_test.cpp -o pm_test && ./pm_test
//   cl /std:c++17 /EHsc /I src test\power_manager_host_test.cpp
#include <cstdio>
#include <cstdlib>
#include "power_manager.h"

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FALHOU linha %d: %s\n", __LINE__, #cond); failures++; } } while (0)

static const PowerConfig CFG = {
    /*startupMs*/ 60000, /*lockedShutdownMs*/ 120000, /*idleShutdownMs*/ 600000, /*warningMs*/ 60000,
    /*repeatMs*/ 5000, /*noAckCutMs*/ 120000, /*piHaltMs*/ 25000, /*minOffMs*/ 3000,
    /*ignitionHoldMs*/ 5000,
};

// Byte 0 da 0x3B3
static const int QUIET = -1;      // rede dormindo, sem 0x3B3
static const int LOCKED = 0x10;
static const int UNLOCKED = 0x14;
static const int IGN = 0x44;      // ignicao ligada (destravado)
static const int IGN_LOCKED = 0x40;
static const int CRANK = 0x24;

// Avanca o tempo de 100 em 100 ms; com key >= 0 chega uma 0x3B3 a cada 100 ms
static uint32_t run(PowerManager &pm, uint32_t &now, uint32_t ms, int key) {
    uint32_t all = 0;
    for (uint32_t t = 0; t < ms; t += 100) {
        now += 100;
        if (key >= 0) pm.keyState(now, (uint8_t)key);
        all |= pm.update(now, key >= 0 ? 10 : 0);
    }
    return all;
}

// Ignicao ligada, desliga, trava: fica com o rele desligado
static void park_and_shut_down(PowerManager &pm, uint32_t &now) {
    run(pm, now, 61000, IGN);
    run(pm, now, 2000, UNLOCKED);
    run(pm, now, 2000, LOCKED);
    run(pm, now, 119000, QUIET);
    pm.piShutdownAck(now);
    run(pm, now, 30000, QUIET);
}

static void test_lock_full_cycle() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    CHECK(run(pm, now, 61000, IGN) == PA_NONE);
    CHECK(run(pm, now, 300000, UNLOCKED) == PA_NONE);  // 5 min destravado: continua ligado
    CHECK(run(pm, now, 2000, LOCKED) == PA_NONE);
    CHECK(run(pm, now, 57000, QUIET) == PA_NONE);
    uint32_t a = run(pm, now, 2000, QUIET);             // 1 min depois de travar
    CHECK(a & PA_SEND_WARNING);
    a = run(pm, now, 60000, QUIET);                     // 2 min depois de travar
    CHECK(a & PA_SEND_SHUTDOWN);
    pm.piShutdownAck(now);
    CHECK(!(run(pm, now, 24000, QUIET) & PA_RELAY_OFF));
    CHECK(run(pm, now, 2000, QUIET) & PA_RELAY_OFF);
    CHECK(run(pm, now, 5000, QUIET) & PA_SLEEP);
    a = run(pm, now, 100, UNLOCKED);                    // 1 frame nao basta
    CHECK(!(a & PA_RELAY_ON));
    a = run(pm, now, 200, UNLOCKED);                    // destravou: liga
    CHECK(a & PA_RELAY_ON);
    CHECK(pm.state() == PowerState::Active);
}

static void test_locked_bus_wakeups_do_not_turn_on() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    park_and_shut_down(pm, now);
    CHECK(!pm.relayOn());
    for (int i = 0; i < 20; i++) {                      // rajadas do carro travado
        CHECK(!(run(pm, now, 10000, LOCKED) & PA_RELAY_ON));
        run(pm, now, 30000, QUIET);
    }
    CHECK(!pm.relayOn());
}

static void test_ignition_turns_on() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    park_and_shut_down(pm, now);
    CHECK(run(pm, now, 500, IGN_LOCKED) & PA_RELAY_ON);  // chave na ignicao sem destravar pelo controle
}

static void test_unlocked_idle_shuts_down_after_10_min() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    // a ignicao conta como ligada ate 5 s depois do ultimo frame com ignicao
    CHECK(!(run(pm, now, 540000, UNLOCKED) & PA_SEND_WARNING));
    uint32_t a = run(pm, now, 6000, UNLOCKED);
    CHECK(a & PA_SEND_WARNING);
    CHECK(!(a & PA_SEND_SHUTDOWN));
    a = run(pm, now, 60000, UNLOCKED);
    CHECK(a & PA_SEND_SHUTDOWN);
    pm.piShutdownAck(now);
    CHECK(run(pm, now, 30000, UNLOCKED) & PA_RELAY_OFF);
    // continua destravado: nao religa sozinho
    CHECK(!(run(pm, now, 60000, UNLOCKED) & PA_RELAY_ON));
    // trava e destrava: religa
    run(pm, now, 1000, LOCKED);
    CHECK(run(pm, now, 1000, UNLOCKED) & PA_RELAY_ON);
}

static void test_unlocked_idle_bus_asleep_still_shuts_down() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    run(pm, now, 2000, UNLOCKED);
    CHECK(run(pm, now, 610000, QUIET) & PA_SEND_SHUTDOWN);  // ignicao "esquecida" nao segura
}

static void test_lock_after_idle_warning() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    CHECK(run(pm, now, 545000, UNLOCKED) & PA_SEND_WARNING);
    CHECK(pm.state() == PowerState::Warned);
    uint32_t a = run(pm, now, 1000, LOCKED);             // travou: novo prazo de 2 min
    CHECK(!(a & (PA_SEND_SHUTDOWN | PA_SEND_CANCELED)));
    CHECK(pm.state() == PowerState::Active);
    a = run(pm, now, 60000, QUIET);
    CHECK(a & PA_SEND_WARNING);
    CHECK(!(a & PA_SEND_SHUTDOWN));
    CHECK(run(pm, now, 60000, QUIET) & PA_SEND_SHUTDOWN);
}

static void test_unlock_cancels_warning() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    run(pm, now, 1000, LOCKED);
    CHECK(run(pm, now, 65000, QUIET) & PA_SEND_WARNING);
    CHECK(run(pm, now, 300, UNLOCKED) & PA_SEND_CANCELED);
    CHECK(pm.state() == PowerState::Active);
    CHECK(!(run(pm, now, 300000, UNLOCKED) & PA_SEND_WARNING));  // agora vale o prazo de 10 min
}

static void test_ignition_cancels_after_shutdown_sent() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    run(pm, now, 1000, LOCKED);
    CHECK(run(pm, now, 126000, QUIET) & PA_SEND_SHUTDOWN);
    CHECK(run(pm, now, 300, CRANK) & PA_SEND_CANCELED);
    CHECK(pm.relayOn());
}

static void test_unlock_while_pi_halting() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    run(pm, now, 1000, LOCKED);
    run(pm, now, 126000, QUIET);
    pm.piShutdownAck(now);
    uint32_t a = run(pm, now, 1000, UNLOCKED);           // motorista voltou
    a |= run(pm, now, 19000, QUIET);
    CHECK(!(a & (PA_RELAY_OFF | PA_RELAY_ON | PA_SEND_CANCELED)));
    a = run(pm, now, 5500, QUIET);
    CHECK(a & PA_RELAY_OFF);                             // completa o desligamento...
    a = run(pm, now, 1000, QUIET);
    CHECK(!(a & PA_RELAY_ON));                           // ...fica desligado o minimo...
    a = run(pm, now, 3000, QUIET);
    CHECK(a & PA_RELAY_ON);                              // ...e liga de novo
}

static void test_no_ack_cuts_anyway() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    run(pm, now, 1000, LOCKED);
    run(pm, now, 126000, QUIET);
    int repeats = 0;
    uint32_t a = 0;
    for (uint32_t t = 0; t < 125000; t += 100) {
        now += 100;
        uint32_t r = pm.update(now, 0);
        if (r & PA_SEND_SHUTDOWN) repeats++;
        a |= r;
    }
    CHECK(repeats >= 20);
    CHECK(a & PA_RELAY_OFF);
    CHECK(!pm.relayOn());
}

static void test_boot_with_quiet_bus_counts_as_locked() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    CHECK(!(run(pm, now, 110000, QUIET) & PA_SEND_WARNING));  // 1 min de partida + 1 min
    CHECK(run(pm, now, 15000, QUIET) & PA_SEND_WARNING);
    CHECK(run(pm, now, 60000, QUIET) & PA_SEND_SHUTDOWN);
}

static void test_boot_unlocked_uses_idle_timeout() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    CHECK(!(run(pm, now, 300000, UNLOCKED) & PA_SEND_WARNING));
}

static void test_host_activity() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    run(pm, now, 1000, LOCKED);
    run(pm, now, 65000, QUIET);
    CHECK(pm.state() == PowerState::Warned);
    CHECK(pm.hostActivity(now) & PA_SEND_CANCELED);
    CHECK(pm.state() == PowerState::Active);
    run(pm, now, 125000, QUIET);
    CHECK(pm.state() == PowerState::ShutdownSent);
    CHECK(pm.hostActivity(now) == PA_NONE);
}

static void test_manual_shutdown_with_car_running() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    pm.piShutdownAck(now);                               // desligar pelo menu do Kodi
    uint32_t a = run(pm, now, 30000, IGN);
    CHECK(a & PA_RELAY_OFF);
    CHECK(a & PA_RELAY_ON);                              // carro ligado: reinicia
}

static void test_sleep_waits_for_quiet_bus() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    run(pm, now, 2000, LOCKED);
    pm.forceOff(now);
    CHECK(run(pm, now, 4000, QUIET) & PA_SLEEP);
    pm.wokeUp(now);
    CHECK(!(run(pm, now, 1500, QUIET) & PA_SLEEP));      // escuta 2 s antes de dormir de novo
    CHECK(run(pm, now, 1000, QUIET) & PA_SLEEP);
    CHECK(!(run(pm, now, 5000, LOCKED) & (PA_RELAY_ON | PA_SLEEP)));
}

static void test_key_events() {
    PowerManager pm(CFG);
    uint32_t now = 0;
    pm.begin(now);
    CHECK(pm.keyState(++now, LOCKED) == KE_NONE);
    CHECK(pm.keyState(++now, LOCKED) == KE_LOCKED);
    CHECK(pm.keyState(++now, LOCKED) == KE_NONE);
    CHECK(pm.keyState(++now, UNLOCKED) == KE_NONE);
    CHECK(pm.keyState(++now, LOCKED) == KE_NONE);         // 1 frame diferente nao muda
    CHECK(!pm.isUnlocked());
    CHECK(pm.keyState(++now, UNLOCKED) == KE_NONE);
    CHECK(pm.keyState(++now, UNLOCKED) == KE_UNLOCKED);
    CHECK(pm.isUnlocked());
    CHECK(pm.keyState(++now, IGN) == KE_NONE);
    CHECK(pm.keyState(++now, IGN) == KE_IGNITION_ON);
    CHECK(pm.keyState(++now, IGN) == KE_NONE);
}

static void test_millis_wraparound() {
    PowerManager pm(CFG);
    uint32_t now = 0xFFFFFFFFu - 30000;
    pm.begin(now);
    run(pm, now, 61000, IGN);
    run(pm, now, 1000, LOCKED);
    CHECK(run(pm, now, 65000, QUIET) & PA_SEND_WARNING);
}

int main() {
    test_lock_full_cycle();
    test_locked_bus_wakeups_do_not_turn_on();
    test_ignition_turns_on();
    test_unlocked_idle_shuts_down_after_10_min();
    test_unlocked_idle_bus_asleep_still_shuts_down();
    test_lock_after_idle_warning();
    test_unlock_cancels_warning();
    test_ignition_cancels_after_shutdown_sent();
    test_unlock_while_pi_halting();
    test_no_ack_cuts_anyway();
    test_boot_with_quiet_bus_counts_as_locked();
    test_boot_unlocked_uses_idle_timeout();
    test_host_activity();
    test_manual_shutdown_with_car_running();
    test_sleep_waits_for_quiet_bus();
    test_key_events();
    test_millis_wraparound();
    if (failures) { std::printf("%d falha(s)\n", failures); return 1; }
    std::printf("ok\n");
    return 0;
}
