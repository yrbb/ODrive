#include <doctest.h>
#include "../MotorControl/nvm_config.hpp"
#include <cstring>
#include <vector>

namespace {
std::vector<uint8_t> stored;
std::vector<uint8_t> pending;
struct Legacy { uint32_t cpr; uint32_t offset; };
struct Extended { uint32_t cpr = 0; uint32_t offset = 0; uint32_t pwm_enabled = 0; };
struct Tail { uint32_t sentinel = 0; };

void save_legacy() {
    ConfigManager manager;
    Legacy encoder{20480, 20573};
    Tail tail{0x12345678};
    REQUIRE(manager.prepare_store());
    REQUIRE(manager.write(&encoder));
    REQUIRE(manager.write(&tail));
    REQUIRE(manager.start_store(nullptr));
    REQUIRE(manager.write(&encoder));
    REQUIRE(manager.write(&tail));
    REQUIRE(manager.finish_store());
}
}

extern "C" {
int NVM_init() { return 0; }
size_t NVM_get_max_write_length() { return 4096; }
int NVM_read(size_t offset, uint8_t* data, size_t length) {
    if (offset > stored.size() || length > stored.size() - offset) return -1;
    std::memcpy(data, stored.data() + offset, length);
    return 0;
}
int NVM_start_write(size_t length) { pending.assign(length, 0); return 0; }
int NVM_write(size_t offset, uint8_t* data, size_t length) {
    if (offset > pending.size() || length > pending.size() - offset) return -1;
    std::memcpy(pending.data() + offset, data, length);
    return 0;
}
int NVM_commit() { stored = pending; return 0; }
}

TEST_CASE("PWM configuration extension reads legacy prefix with its original CRC") {
    save_legacy();
    Extended encoder;
    Tail tail;
    ConfigManager manager;
    REQUIRE(manager.start_load());
    REQUIRE(manager.read(&encoder));
    CHECK_FALSE(manager.read(&tail));
    encoder = {}; // Startup clears partial data before trying the legacy layout.
    REQUIRE(manager.start_load());
    REQUIRE(manager.read(&encoder, sizeof(Legacy)));
    REQUIRE(manager.read(&tail));
    REQUIRE(manager.finish_load(nullptr));
    CHECK(encoder.cpr == 20480);
    CHECK(encoder.offset == 20573);
    CHECK(encoder.pwm_enabled == 0);
    CHECK(tail.sentinel == 0x12345678);
}

TEST_CASE("PWM legacy migration rejects corrupt data and invalid read lengths") {
    save_legacy();
    stored[0] ^= 1;
    ConfigManager manager;
    Extended encoder;
    Tail tail;
    REQUIRE(manager.start_load());
    REQUIRE(manager.read(&encoder, sizeof(Legacy)));
    REQUIRE(manager.read(&tail));
    CHECK_FALSE(manager.finish_load(nullptr));
    REQUIRE(manager.start_load());
    CHECK_FALSE(manager.read(&encoder, sizeof(Extended) + 1));
}
