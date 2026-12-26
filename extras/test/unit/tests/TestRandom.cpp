#include <boost/test/unit_test.hpp>
#include <algorithm>
#include <functional>
#include <vector>

#include "TestHal.hpp"

namespace {
class ByteSource : public PhysicalLayer {
  public:
    std::vector<uint8_t> bytes;
    size_t pos = 0;

    uint8_t randomByte() override {
      BOOST_REQUIRE(pos < bytes.size());
      return(bytes[pos++]);
    }

    Module* getMod() override { return(nullptr); }
};

class RandomHal : public TestHal {
  public:
    std::vector<std::vector<uint8_t>> transfers;
    int16_t transferStatus = RADIOLIB_ERR_NONE;
    std::function<void(const uint8_t*, size_t, uint8_t*)> reply;

    int16_t spiTransfer(uint8_t* out, size_t len, uint8_t* in) override {
      transfers.emplace_back(out, out + len);
      memset(in, 0x22, len);
      reply(out, len, in);
      return(transferStatus);
    }

    unsigned long elapsedUs = 0;
    unsigned long millis() override { return(elapsedUs / 1000); }
    void delay(unsigned long ms) override { elapsedUs += ms * 1000; }
    void delayMicroseconds(unsigned long us) override { elapsedUs += us; }
};

struct RandomFixture {
  RandomHal hal;
  EmulatedRadio hardware;
  Module mod{&hal, EMULATED_RADIO_NSS_PIN, EMULATED_RADIO_IRQ_PIN, EMULATED_RADIO_RST_PIN, EMULATED_RADIO_GPIO_PIN};

  RandomFixture() {
    hal.connectRadio(&hardware);
    mod.init();
  }
};

struct RssiFixture : RandomFixture {
  std::vector<unsigned long> readings;
  uint8_t regs[128] = {};

  void emulateRssi(uint8_t addr) {
    hal.reply = [this, addr](const uint8_t* out, size_t len, uint8_t* in) {
      if(len == 2) {
        if(out[0] == addr) {
          BOOST_REQUIRE_LT(readings.size(), 8U);
          in[1] = 0xFE | ((0x96 >> readings.size()) & 1);
          readings.push_back(hal.elapsedUs);
        } else if(out[0] & 0x80) {
          regs[out[0] & 0x7F] = out[1];
        } else {
          in[1] = regs[out[0]];
        }
      }
    };
  }

  void checkSpacing(unsigned long intervalUs) {
    BOOST_REQUIRE_EQUAL(readings.size(), 8U);
    for(size_t i = 1; i < readings.size(); i++) {
      BOOST_TEST(readings[i] - readings[i - 1] >= intervalUs);
    }
    readings.clear();
  }
};

struct SxFixture : RandomFixture {
  SX1262 radio{&mod};
  uint8_t lna = 0x55, mixer = 0xA5;
  bool failRx = false;
  unsigned int samples = 0;

  SxFixture() {
    mod.spiConfig.stream = true;
    mod.spiConfig.widths[RADIOLIB_MODULE_SPI_WIDTH_ADDR] = Module::BITS_16;
    mod.spiConfig.widths[RADIOLIB_MODULE_SPI_WIDTH_CMD] = Module::BITS_8;
    mod.spiConfig.cmds[RADIOLIB_MODULE_SPI_COMMAND_READ] = 0x1D;
    mod.spiConfig.cmds[RADIOLIB_MODULE_SPI_COMMAND_WRITE] = 0x0D;
    mod.spiConfig.cmds[RADIOLIB_MODULE_SPI_COMMAND_STATUS] = 0xC0;
    mod.spiConfig.statusPos = 1;
    mod.spiConfig.parseStatusCb = SX126x::SPIparseStatus;
    hal.reply = [this](const uint8_t* out, size_t len, uint8_t* in) {
      if(out[0] == 0x82) {
        BOOST_TEST((lna & 0x01) == 0);
        BOOST_TEST((mixer & 0x80) == 0);
        if(failRx) {
          in[1] = RADIOLIB_SX126X_STATUS_CMD_FAILED;
        }
      } else if((len >= 3) && (out[0] == 0x1D) && (out[1] == 0x08) && (out[2] == 0x19)) {
        BOOST_REQUIRE_EQUAL(len, 8U);
        const uint8_t sample[] = { uint8_t(++samples), 0x00, 0xFF, 0xC6 };
        memcpy(in + 4, sample, sizeof(sample));
      } else if((len >= 4) && (out[1] == 0x08) && ((out[2] == 0xE2) || (out[2] == 0xE5))) {
        uint8_t& reg = (out[2] == 0xE2) ? lna : mixer;
        if(out[0] == 0x1D) {
          BOOST_REQUIRE_EQUAL(len, 5U);
          in[4] = reg;
        } else if(out[0] == 0x0D) {
          reg = out[3];
        }
      }
    };
  }
};
}

BOOST_AUTO_TEST_SUITE(suite_Random)

BOOST_FIXTURE_TEST_CASE(SX126x_AnalogSettings, SxFixture) {
  failRx = true;
  BOOST_TEST(radio.randomByte() == 0);
  BOOST_TEST(lna == 0x55);
  BOOST_TEST(mixer == 0xA5);
  BOOST_TEST(std::count(hal.transfers.begin(), hal.transfers.end(), std::vector<uint8_t>{0x0D, 0x08, 0xE5, 0x25}) == 1);

  // when the RNG is already enabled, neither bit should be set on return
  lna = 0x54;
  mixer = 0x25;
  radio.randomByte();
  BOOST_TEST(lna == 0x54);
  BOOST_TEST(mixer == 0x25);
}

BOOST_FIXTURE_TEST_CASE(SX126x_Burst, SxFixture) {
  BOOST_TEST(radio.randomByte() == 1);
  BOOST_TEST(lna == 0x55);
  BOOST_TEST(mixer == 0xA5);
  BOOST_TEST(std::count(hal.transfers.begin(), hal.transfers.end(), std::vector<uint8_t>{0x80, 0x00}) == 1);
  size_t count = hal.transfers.size();
  BOOST_TEST(radio.randomByte() == 0);
  BOOST_TEST(radio.randomByte() == 0xFF);
  BOOST_TEST(radio.randomByte() == 0xC6);
  BOOST_TEST(hal.transfers.size() == count);
  BOOST_TEST(radio.randomByte() == 2);
  radio.reset(false);
  BOOST_TEST(radio.randomByte() == 3);
}

BOOST_FIXTURE_TEST_CASE(LR_GetRandomNumber, RandomFixture) {
  LR1110 lr11(&mod);
  LR2021 lr20(&mod);
  unsigned int samples = 0;
  bool fail = false;
  hal.reply = [&](const uint8_t*, size_t len, uint8_t* in) {
    in[0] = RADIOLIB_LRXXXX_STAT_1_CMD_OK;
    if(len > 2) {
      in[0] = fail ? RADIOLIB_LRXXXX_STAT_1_CMD_PERR : RADIOLIB_LRXXXX_STAT_1_CMD_DAT;
      const uint8_t sample[] = { 0xC6, 0xFF, 0, uint8_t(++samples) };
      memcpy(in + len - sizeof(sample), sample, sizeof(sample));
    }
  };

  mod.spiConfig.widths[RADIOLIB_MODULE_SPI_WIDTH_STATUS] = Module::BITS_8;
  BOOST_TEST(lr11.randomByte() == 1);
  BOOST_REQUIRE_EQUAL(hal.transfers.size(), 2U);
  BOOST_TEST(hal.transfers[0] == (std::vector<uint8_t>{0x01, 0x20}));
  BOOST_TEST(hal.transfers[1].size() == 5U);

  mod.spiConfig.widths[RADIOLIB_MODULE_SPI_WIDTH_STATUS] = Module::BITS_16;
  BOOST_TEST(lr20.randomByte() == 2);
  BOOST_REQUIRE_EQUAL(hal.transfers.size(), 4U);
  BOOST_TEST(hal.transfers[2] == (std::vector<uint8_t>{0x01, 0x26}));
  BOOST_TEST(hal.transfers[3].size() == 6U);
  for(auto radio : std::vector<PhysicalLayer*>{&lr11, &lr20}) {
    BOOST_TEST(radio->randomByte() == 0);
    BOOST_TEST(radio->randomByte() == 0xFF);
    BOOST_TEST(radio->randomByte() == 0xC6);
  }
  BOOST_TEST(hal.transfers.size() == 4U);

  fail = true;
  BOOST_TEST(lr20.randomByte() == 0);
  fail = false;
  BOOST_TEST(lr20.randomByte() == 4);
  lr20.reset();
  BOOST_TEST(lr20.randomByte() == 5);
}

BOOST_AUTO_TEST_CASE(PhysicalLayer_Bounds) {
  ByteSource radio;
  BOOST_TEST(radio.random(0) == 0);
  BOOST_TEST(radio.random(-1) == 0);
  BOOST_TEST(radio.random(5, 5) == 5);
  BOOST_TEST(radio.random(5, -1) == 5);

  radio.bytes = { 0x80, 0, 0, 0,  0, 0, 0, 0,  0xFF, 0xFF, 0xFF, 0xFE,  0x80, 0, 0, 0 };
  BOOST_TEST(radio.random(INT32_MAX) == 1);
  BOOST_TEST(radio.random(INT32_MIN, INT32_MAX) == INT32_MIN);
  BOOST_TEST(radio.random(INT32_MIN, INT32_MAX) == INT32_MAX - 1);
  BOOST_TEST(radio.random(INT32_MIN, INT32_MAX) == 0);
  BOOST_TEST(radio.pos == radio.bytes.size());
}

BOOST_AUTO_TEST_CASE(PhysicalLayer_Rejection) {
  ByteSource radio;
  radio.bytes = { 0xFF, 0xFF, 0xFF, 0xFF,  0, 0, 0, 7,  0xFF, 0xFF, 0xFF, 0xFF };
  BOOST_TEST(radio.random(10) == 7);
  BOOST_TEST(radio.random(256) == 255);
  BOOST_TEST(radio.pos == radio.bytes.size());

  radio.bytes.assign(32 * 4, 0xFF);
  radio.pos = 0;
  BOOST_TEST(radio.random(-10, 0) == -10);
  BOOST_TEST(radio.pos == radio.bytes.size());
}

BOOST_FIXTURE_TEST_CASE(CC1101_Rssi, RssiFixture) {
  CC1101 radio(&mod);
  mod.spiConfig.cmds[RADIOLIB_MODULE_SPI_COMMAND_READ] = 0x80;
  mod.spiConfig.cmds[RADIOLIB_MODULE_SPI_COMMAND_WRITE] = 0x00;
  emulateRssi(0xF4);
  BOOST_TEST(radio.randomByte() == 0x96);
  checkSpacing(552);
  BOOST_TEST(hal.transfers.back()[0] == RADIOLIB_CC1101_CMD_IDLE);
}

BOOST_FIXTURE_TEST_CASE(Si443x_Rssi, RssiFixture) {
  Si4432 radio(&mod);
  emulateRssi(0x26);
  BOOST_TEST(radio.randomByte() == 0);
  BOOST_TEST(hal.transfers.empty());
  radio.bitRate = 123;
  BOOST_TEST(radio.randomByte() == 0x96);
  checkSpacing(32521);
  BOOST_TEST(regs[0x07] == RADIOLIB_SI443X_XTAL_ON);
}

BOOST_FIXTURE_TEST_CASE(SX127x_Rssi, RssiFixture) {
  SX1276 radio(&mod);
  regs[0x01] = RADIOLIB_SX127X_LORA;
  emulateRssi(0x2C);
  BOOST_TEST(radio.randomByte() == 0x96);
  checkSpacing(1000);
  BOOST_TEST(regs[0x01] == (RADIOLIB_SX127X_LORA | RADIOLIB_SX127X_STANDBY));

  regs[0x01] = RADIOLIB_SX127X_FSK_OOK;
  emulateRssi(0x11);
  BOOST_TEST(radio.randomByte() == 0x96);
  checkSpacing(1000);
  BOOST_TEST(regs[0x01] == RADIOLIB_SX127X_STANDBY);
}

BOOST_FIXTURE_TEST_CASE(RF69_Rssi, RssiFixture) {
  RF69 radio(&mod);
  emulateRssi(0x24);
  auto handleRegister = hal.reply;
  unsigned int starts = 0;
  bool stalled = false;
  hal.reply = [&](const uint8_t* out, size_t len, uint8_t* in) {
    handleRegister(out, len, in);
    if(out[0] == 0xA3) {
      BOOST_TEST(out[1] == RADIOLIB_RF69_RSSI_START);
      starts++;
    } else if(out[0] == 0x23) {
      hal.delay(1);
      if(!stalled) {
        regs[0x23] = RADIOLIB_RF69_RSSI_DONE;
      }
    }
  };

  BOOST_TEST(radio.randomByte() == 0x96);
  BOOST_TEST(starts == 8U);
  checkSpacing(2000);
  BOOST_TEST(regs[0x01] == RADIOLIB_RF69_STANDBY);

  stalled = true;
  BOOST_TEST(radio.randomByte() == 0);
  BOOST_TEST(readings.empty());
  BOOST_TEST(regs[0x01] == RADIOLIB_RF69_STANDBY);
}

BOOST_FIXTURE_TEST_CASE(LR_TransferError, RandomFixture) {
  LR1110 radio(&mod);
  bool fail = true;
  hal.reply = [&](const uint8_t*, size_t len, uint8_t* in) {
    in[0] = RADIOLIB_LRXXXX_STAT_1_CMD_OK;
    hal.transferStatus = (fail && len > 2) ? RADIOLIB_ERR_UNKNOWN : RADIOLIB_ERR_NONE;
  };
  BOOST_TEST(radio.randomByte() == 0);
  fail = false;
  BOOST_TEST(radio.randomByte() == 0x22);
  BOOST_TEST(hal.transfers.size() == 4U);
}

BOOST_FIXTURE_TEST_CASE(SX126x_TransferError, SxFixture) {
  auto handleRegister = hal.reply;
  hal.reply = [&](const uint8_t* out, size_t len, uint8_t* in) {
    handleRegister(out, len, in);
    hal.transferStatus = (out[0] == 0x1D && len == 8) ? RADIOLIB_ERR_UNKNOWN : RADIOLIB_ERR_NONE;
  };
  BOOST_TEST(radio.randomByte() == 0);
  BOOST_TEST(lna == 0x55);
  BOOST_TEST(mixer == 0xA5);
  hal.reply = handleRegister;
  BOOST_TEST(radio.randomByte() == 2);
}

BOOST_FIXTURE_TEST_CASE(LoRaWAN_RestoreSeed, SxFixture) {
  static uint8_t saved[RADIOLIB_LORAWAN_SESSION_BUF_SIZE];
  const uint8_t key[16] = {};
  LoRaWANNode node(&radio, &EU868);
  node.setCallbackStoreSession([](uint8_t* buf, size_t len) { memcpy(saved, buf, len); });
  BOOST_REQUIRE_EQUAL(node.beginABP(1, nullptr, nullptr, key, key), RADIOLIB_ERR_NONE);
  BOOST_REQUIRE_EQUAL(node.activateABP(), RADIOLIB_LORAWAN_NEW_SESSION);
  BOOST_TEST(samples == 1U);

  LoRaWANNode restored(&radio, &EU868);
  restored.setCallbackRestoreSession([](uint8_t* buf, size_t len) { memcpy(buf, saved, len); });
  BOOST_REQUIRE_EQUAL(restored.beginABP(1, nullptr, nullptr, key, key), RADIOLIB_ERR_NONE);
  BOOST_REQUIRE_EQUAL(restored.loadBuffers(), RADIOLIB_ERR_NONE);
  BOOST_REQUIRE_EQUAL(restored.activateABP(), RADIOLIB_LORAWAN_SESSION_RESTORED);
  BOOST_TEST(samples == 2U);
}

BOOST_AUTO_TEST_SUITE_END()
