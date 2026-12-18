// Runs the real DataGuard sketch against a fake SD card.
// Each case runs in its own process, like a fresh power-up.
// CI builds this twice: -DDG_SAVE_EVERY=1 and -DDG_SAVE_EVERY=10.

#include "../../DataGuard_v07_STM32_Cloud_Build/DataGuard_STM32_BuildTest/DataGuard_STM32_BuildTest.ino"

#include <cstdarg>
#include <cstring>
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

// Records in one save.
static const uint32_t N = SAVE_EVERY;

__attribute__((format(printf, 1, 2)))
static std::string fmt(const char *pattern, ...) {

  char buffer[160];

  va_list args;
  va_start(args, pattern);
  std::vsnprintf(buffer, sizeof(buffer), pattern, args);
  va_end(args);

  return buffer;
}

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

static bool contains(const std::string &where, const std::string &what) {

  return where.find(what) != std::string::npos;
}

static bool says(const Print &where, const std::string &what) {

  return contains(where.text, what);
}

// Boots, takes one full save of readings, and checks that they
// land in a new file with the expected IDs and that old files
// are untouched.

static void expectResume(const char *file, uint32_t id) {

  const auto before = SD.files;

  CHECK(boot());
  CHECK(diagnosticStage == 4);
  CHECK(std::string(activeFile) == file);
  CHECK(before.count(file) == 0);

  for (uint32_t i = 0; i < N; ++i) {

    sample();
  }

  CHECK(lastId == id + N - 1);
  CHECK(pendingCount == 0);

  const Bytes &added = SD.files[file];

  CHECK(added.size() == N * RECORD_SIZE);

  if (added.size() == N * RECORD_SIZE) {

    for (uint32_t i = 0; i < N; ++i) {

      const uint8_t *r = added.data() + i * RECORD_SIZE;

      CHECK(validRecord(r));
      CHECK(get32(r + 8) == id + i);
    }
  }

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

  CHECK(says(uartLog, "DataGuard v0.10.0\n"));
  CHECK(says(uartLog, N == 1
    ? std::string("Policy: per-record, save every 1 record\n")
    : fmt("Policy: periodic, save every %u records\n", N)));
  CHECK(says(uartLog, "Recovery time 0 ms, logging from 500 ms after reset\n"));
}

static void cleanCard() {

  SD.files["DG00.BIN"] = {};
  SD.files["DG01.BIN"] = records({1, 2, 3});
  SD.files["DG02.BIN"] = records({4, 5});

  expectResume("DG03.BIN", 6);
  expectFlags(0, 0, 0, 0, 0);
  CHECK(goodRecords == 5);
  CHECK(says(oled, "DataGuard  DG03.BIN"));
  CHECK(says(uartLog, fmt("ID 6  T 22.3 C  H 70.8 %%  waiting 1 of %u\n", N)));
  CHECK(says(uartLog, fmt("saved 6..%u to DG03.BIN in 0 us\n", 5 + N)));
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
  CHECK(pendingCount == 0);
  CHECK(sensorErrors == 1);
  CHECK(SD.files["DG00.BIN"].empty());
  CHECK(says(oled, "NO DATA"));
  CHECK(says(uartLog, "DHT22 read failed, errors 1 of 1\n"));
}

// Readings stay in RAM, and off the card, until N are waiting.

static void waitInRam() {

  CHECK(boot());

  for (uint32_t i = 1; i < N; ++i) {

    sample();

    CHECK(SD.files["DG00.BIN"].empty());
    CHECK(lastId == 0);
    CHECK((uint32_t)pendingCount == i);
  }

  if (N > 1) {

    CHECK(says(uartLog, fmt("ID %u  T 22.3 C  H 70.8 %%  waiting %u of %u\n", N - 1, N - 1, N)));
    CHECK(says(oled, fmt("Saved 0 Wait %u/%u", N - 1, N)));
  }

  CHECK(!says(uartLog, "saved "));

  sample();

  CHECK(lastId == N);
  CHECK(pendingCount == 0);
  CHECK(savesDone == 1);
  CHECK(SD.files["DG00.BIN"].size() == N * RECORD_SIZE);
  CHECK(says(uartLog, fmt("saved 1..%u to DG00.BIN in 0 us\n", N)));

  if (N > 1) {

    CHECK(says(oled, fmt("Saved %u Wait 0/%u", N, N)));
  }
}

// A power cut ends the child process that runs `work`. The UART
// text and the card it leaves come back through a pipe. This
// process has not booted yet, so it then starts on that card
// like a fresh power-up.

static std::string cutLog;

static void putChunk(std::string &out, const std::string &s) {

  const uint32_t n = (uint32_t)s.size();

  out.append(reinterpret_cast<const char *>(&n), sizeof(n));
  out += s;
}

static bool getChunk(const std::string &in, size_t &at, std::string &s) {

  uint32_t n = 0;

  if (in.size() - at < sizeof(n)) return false;

  std::memcpy(&n, in.data() + at, sizeof(n));
  at += sizeof(n);

  if (in.size() - at < n) return false;

  s.assign(in, at, n);
  at += n;

  return true;
}

static bool powerCutDuring(void (*work)()) {

  int fd[2];

  if (pipe(fd) != 0) return false;

  const pid_t child = fork();

  if (child < 0) return false;

  if (child == 0) {

    close(fd[0]);

    try {

      work();

    } catch (const PowerCut &) {

    } catch (const Halted &) {

      _exit(3);
    }

    std::string out;

    putChunk(out, uartLog.text);

    for (const auto &f : SD.files) {

      putChunk(out, f.first);
      putChunk(out, std::string(f.second.begin(), f.second.end()));
    }

    size_t sent = 0;

    while (sent < out.size()) {

      const ssize_t n = ::write(fd[1], out.data() + sent, out.size() - sent);

      if (n <= 0) _exit(4);

      sent += (size_t)n;
    }

    close(fd[1]);
    _exit(0);
  }

  close(fd[1]);

  std::string in;
  char buffer[4096];
  ssize_t n = 0;

  while ((n = ::read(fd[0], buffer, sizeof(buffer))) > 0) {

    in.append(buffer, (size_t)n);
  }

  close(fd[0]);

  int status = 1;

  if (waitpid(child, &status, 0) != child || status != 0) return false;

  size_t at = 0;

  if (!getChunk(in, at, cutLog)) return false;

  SD.files.clear();

  std::string name;
  std::string data;

  while (at < in.size()) {

    if (!getChunk(in, at, name) || !getChunk(in, at, data)) return false;

    SD.files[name] = Bytes(data.begin(), data.end());
  }

  return true;
}

// Two saves finish, then N - 1 more readings wait in RAM when
// the power fails. No save is running at the cut.

static void runThenCutWhileWaiting() {

  if (!boot()) _exit(5);

  for (uint32_t i = 0; i < 3 * N - 1; ++i) {

    sample();
  }
}

// Two saves finish, then the power fails part way through the
// third save: half the batch and 16 bytes of the next record
// reach the card.

static void runThenCutDuringSave() {

  if (!boot()) _exit(5);

  for (uint32_t i = 0; i < 3 * N - 1; ++i) {

    sample();
  }

  fakeCutAfterBytes = (long)((N / 2) * RECORD_SIZE + 16);

  sample();
}

static void cutWhileWaiting() {

  CHECK(powerCutDuring(runThenCutWhileWaiting));

  const uint32_t saved = 2 * N;

  CHECK(contains(cutLog, fmt("saved %u..%u to DG00.BIN", N + 1, saved)));
  CHECK(!contains(cutLog, fmt("saved %u..", saved + 1)));

  if (N > 1) {

    CHECK(contains(cutLog, fmt("ID %u  T 22.3 C  H 70.8 %%  waiting %u of %u\n", 3 * N - 1, N - 1, N)));
  }

  // Only the records the laptop saw as saved are on the card.

  CHECK(SD.files["DG00.BIN"].size() == saved * RECORD_SIZE);

  expectResume("DG01.BIN", saved + 1);
  expectFlags(0, 0, 0, 0, 0);
  CHECK(goodRecords == saved);
}

static void cutDuringSave() {

  CHECK(powerCutDuring(runThenCutDuringSave));

  const uint32_t whole = 2 * N + N / 2;

  CHECK(contains(cutLog, fmt("saved %u..%u to DG00.BIN", N + 1, 2 * N)));
  CHECK(!contains(cutLog, fmt("saved %u..", 2 * N + 1)));
  CHECK(SD.files["DG00.BIN"].size() == whole * RECORD_SIZE + 16);

  // Every saved record survives, the cut record is flagged as
  // a partial tail, and logging continues after it.

  expectResume("DG01.BIN", whole + 1);
  expectFlags(0, 0, 0, 1, 0);
  CHECK(goodRecords == whole);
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

  std::printf("Policy: save every %u record(s)\n", N);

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
    {"readings wait in RAM until a save", waitInRam},
    {"power cut while readings wait loses only those", cutWhileWaiting},
    {"power cut during a save keeps every earlier save", cutDuringSave},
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
