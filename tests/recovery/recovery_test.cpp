// Runs the real DataGuard sketch against a fake SD card.
// Each case runs in its own process, like a fresh power-up.

#include "../../DataGuard_v07_STM32_Cloud_Build/DataGuard_STM32_BuildTest/DataGuard_STM32_BuildTest.ino"

#include <sys/wait.h>
#include <unistd.h>

static bool passed = true;

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      passed = false; \
      std::printf("    line %d failed: %s\n", __LINE__, #condition); \
    } \
  } while (0)

static Bytes records(std::initializer_list<uint32_t> ids) {

  Bytes out;

  for (uint32_t id : ids) {

    uint8_t r[RECORD_SIZE];

    buildRecord(r, id, id * SAMPLE_MS, 223, 708);

    out.insert(out.end(), r, r + RECORD_SIZE);
  }

  return out;
}

static Bytes damaged(Bytes data, size_t index) {

  data[index * RECORD_SIZE + 17] ^= 0x01;

  return data;
}

static bool boot() {

  try {

    setup();

  } catch (const Halted &) {

    return false;
  }

  return true;
}

static void sample() {

  fakeMillis = nextDeadline;

  loop();
}

static bool says(const Print &where, const char *text) {

  return where.text.find(text) != std::string::npos;
}

// Boots, stores one record, and checks that it lands in a new
// file with the expected ID and that old files are untouched.

static void expectResume(const char *file, uint32_t id) {

  const auto before = SD.files;

  CHECK(boot());
  CHECK(diagnosticStage == 4);
  CHECK(std::string(activeFile) == file);
  CHECK(before.count(file) == 0);

  sample();

  CHECK(lastId == id);

  const Bytes &added = SD.files[file];

  CHECK(added.size() == RECORD_SIZE);
  CHECK(added.size() == RECORD_SIZE && validRecord(added.data()));
  CHECK(added.size() == RECORD_SIZE && get32(added.data() + 8) == id);

  for (const auto &old : before) {

    CHECK(SD.files[old.first] == old.second);
  }
}

static void expectFlags(uint32_t bad, uint32_t missing, uint32_t duplicate, uint32_t tails, uint8_t files) {

  CHECK(damagedRecords == bad);
  CHECK(missingIds == missing);
  CHECK(duplicateIds == duplicate);
  CHECK(partialTails == tails);
  CHECK(missingFiles == files);
}

static void emptyCard() {

  expectResume("DG00.BIN", 1);
  expectFlags(0, 0, 0, 0, 0);
}

static void cleanCard() {

  SD.files["DG00.BIN"] = {};
  SD.files["DG01.BIN"] = records({1, 2, 3});
  SD.files["DG02.BIN"] = records({4, 5});

  expectResume("DG03.BIN", 6);
  expectFlags(0, 0, 0, 0, 0);
  CHECK(goodRecords == 5);
  CHECK(says(oled, "DataGuard  DG03.BIN"));
  CHECK(says(uartLog, "ID 6  T 22.3 C  H 70.8 %  saved DG03.BIN\n"));
}

static void damagedInMiddle() {

  SD.files["DG00.BIN"] = damaged(records({1, 2, 3, 4, 5}), 1);

  expectResume("DG01.BIN", 6);
  expectFlags(1, 0, 0, 0, 0);
  CHECK(goodRecords == 4);
  CHECK(says(oled, "DG01.BIN  Bad 1 Gap 0"));
  CHECK(says(uartLog, "damaged 1, missing IDs 0"));
}

static void damagedLastRecord() {

  SD.files["DG00.BIN"] = damaged(records({1, 2, 3}), 2);

  expectResume("DG01.BIN", 4);
  expectFlags(1, 0, 0, 0, 0);
}

static void damagedAcrossFiles() {

  SD.files["DG00.BIN"] = damaged(records({1, 2, 3}), 2);
  SD.files["DG01.BIN"] = damaged(records({4, 5}), 0);

  expectResume("DG02.BIN", 6);
  expectFlags(2, 0, 0, 0, 0);
}

static void missingRecords() {

  SD.files["DG00.BIN"] = records({1, 2, 5, 6});

  expectResume("DG01.BIN", 7);
  expectFlags(0, 2, 0, 0, 0);
  CHECK(says(oled, "Bad 0 Gap 2"));
}

static void duplicateRecord() {

  SD.files["DG00.BIN"] = records({1, 2, 2, 3});

  expectResume("DG01.BIN", 4);
  expectFlags(0, 0, 1, 0, 0);
}

static void interruptedWrite() {

  Bytes data = records({1, 2, 3, 4});

  data.resize(3 * RECORD_SIZE + 11);
  SD.files["DG00.BIN"] = data;

  expectResume("DG01.BIN", 4);
  expectFlags(0, 0, 0, 1, 0);
}

static void missingFile() {

  SD.files["DG00.BIN"] = records({1, 2});
  SD.files["DG02.BIN"] = records({5, 6});

  expectResume("DG03.BIN", 7);
  expectFlags(0, 2, 0, 0, 1);
}

static void sensorFailure() {

  fakeTemperature = NAN;

  CHECK(boot());

  sample();

  CHECK(lastId == 0);
  CHECK(sensorErrors == 1);
  CHECK(SD.files["DG00.BIN"].empty());
  CHECK(says(oled, "NO DATA"));
  CHECK(says(uartLog, "DHT22 read failed, errors 1 of 1\n"));
}

static void expectHalt(uint8_t stage, const char *message) {

  const auto before = SD.files;

  CHECK(!boot());
  CHECK(diagnosticStage == stage);
  CHECK(says(uartLog, message));
  CHECK(says(oled, message));
  CHECK(SD.files == before);
}

static void cardMissing() {

  SD.present = false;

  expectHalt(2, "SD initialization");
}

static void cardReadError() {

  SD.files["DG00.BIN"] = records({1, 2});
  fakeReadError = true;

  expectHalt(3, "Cannot read existing segment");
}

static void segmentLimit() {

  char name[13];

  for (uint8_t i = 0; i < MAX_SEGMENTS; ++i) {

    filenameFor(i, name);
    SD.files[name] = records({(uint32_t)i + 1});
  }

  expectHalt(3, "Segment limit reached");
}

int main() {

  const struct {
    const char *name;
    void (*run)();
  } cases[] = {
    {"empty card starts at ID 1", emptyCard},
    {"clean card continues without flags", cleanCard},
    {"damaged record in the middle", damagedInMiddle},
    {"damaged last record, ID not reused", damagedLastRecord},
    {"damaged records in two files", damagedAcrossFiles},
    {"missing records", missingRecords},
    {"duplicate record", duplicateRecord},
    {"partial record from an interrupted write", interruptedWrite},
    {"missing file", missingFile},
    {"sensor failure stores nothing", sensorFailure},
    {"no card halts at stage 2", cardMissing},
    {"card read error halts at stage 3", cardReadError},
    {"full card halts at stage 3", segmentLimit},
  };

  int failures = 0;

  for (const auto &c : cases) {

    std::printf("%s\n", c.name);
    std::fflush(stdout);

    const pid_t child = fork();

    if (child == 0) {

      c.run();
      std::fflush(stdout);
      _exit(passed ? 0 : 1);
    }

    int status = 1;

    if (child < 0 || waitpid(child, &status, 0) != child || status != 0) {

      ++failures;
      std::printf("  FAILED\n");
    }
  }

  std::printf("%zu cases, %d failed\n", sizeof(cases) / sizeof(cases[0]), failures);

  return failures == 0 ? 0 : 1;
}
