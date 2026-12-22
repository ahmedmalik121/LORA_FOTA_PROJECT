// PC run of the real DeviceA_OTA.ino + FOTA engine against the real Device B block server.
// Flash, Device B state and simulated time live in shared memory; every "reset" of
// Device A is a new child process (fresh RAM, same flash), like a real power cycle.
#include "Arduino.h"
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstdlib>
#include "radio_link.h"
#include "low_power.h"
#include "flash_driver.h"
#include "fota_engine.h"
#include "block_server.h"
#include "package_store.h"

enum { EXIT_DONE = 0, EXIT_RESET = 3, EXIT_TIMEOUT = 4 };
enum { EV_NEW_PACKAGE = 1, EV_UNAVAILABLE = 2, EV_READY_AGAIN = 3 };
const uint32_t FLASH_BYTES = 256 * 1024, PKG = 205056;

struct Event { uint32_t atFotaReads; int action; int param; int done; };
struct Shm
{
  uint8_t  flash[FLASH_BYTES];
  uint8_t  pkg[4][PKG];
  int      cur; int ready; int nfa; int seq;
  uint64_t timeMs;
  Event    ev[8]; int nev;
  uint32_t bFotaReads, exchanges, rng, lossPermille, losses;
  uint32_t resetAt[8]; int nreset, resetIdx;
  uint32_t resetAtErase, eraseCount, resets;
  uint32_t finishedCycles;
  uint8_t  lastAStatus; int sawInProgress, sawFwRead, successSeen;
};
static Shm *shm;

SerialStub Serial;
ScbStub scbStub = {0x0800D000};
RccStub rccStub = {(1u << 26)};
RadioDiagnostics lastRadioDiagnostics() { RadioDiagnostics d = {}; return d; }
uint32_t SystemCoreClock = 48000000;
uint32_t millis() { return (uint32_t)shm->timeMs; }
void delay(uint32_t d) { shm->timeMs += d; }
void pinMode(uint32_t, int) {}
void digitalWrite(uint32_t, int) {}

// ---- low_power stand-ins ----
bool startLowPower() { return true; }
uint64_t rtcNowMs() { return shm->timeMs; }
void lowPowerSleepUntil(uint64_t t, volatile bool *) { if (t > shm->timeMs) shm->timeMs = t; }
SleepDiagnostics lastSleepDiagnostics() { SleepDiagnostics d = {}; return d; }

// ---- flash_driver on the shared flash ----
static uint8_t *at(uint32_t a) { return &shm->flash[a - 0x08000000u]; }
void flashDriverBegin() {}
bool flashDriverErasePage(uint32_t a)
{
  shm->eraseCount++;
  if (shm->resetAtErase && shm->eraseCount == shm->resetAtErase)
  {
    memset(at(a), 0x5A, 1024);            // power cut half way through the erase
    printf("  >>> POWER CUT during flash erase of 0x%08X\n", (unsigned)a);
    fflush(stdout); _exit(EXIT_RESET);
  }
  memset(at(a), 0xFF, 2048);
  return true;
}
bool flashDriverWriteDoubleWord(uint32_t a, uint64_t v)
{
  for (int i = 0; i < 8; i++) if (at(a)[i] != 0xFF) return false;
  memcpy(at(a), &v, 8);
  return true;
}
bool flashDriverReadChecked(uint32_t a, uint8_t d[], size_t n) { memcpy(d, at(a), n); return true; }

// ---- Device B package store on the shared state ----
bool packageIsReady() { return shm->ready; }
void packageCopy(uint32_t o, uint8_t d[], size_t n) { memcpy(d, &shm->pkg[shm->cur][o], n); }
bool newFirmwareFlag() { return shm->nfa; }
void clearNewFirmwareFlag() { shm->nfa = 0; }
uint8_t packageSequence() { return (uint8_t)(shm->seq & 63); }

// ---- radio: one exchange with Device B ----
extern bool fotaActive;
extern FotaWorkArea fotaWork;
static uint32_t rnd() { shm->rng ^= shm->rng << 13; shm->rng ^= shm->rng >> 17; shm->rng ^= shm->rng << 5; return shm->rng; }
int16_t startRadio(bool) { return 0; }
int16_t sleepRadio() { return 0; }

ExchangeResult sendAndWaitForReply(const uint8_t req[], size_t len, uint8_t rsp[], size_t max,
                                   size_t &rlen, uint32_t, float &rssi, float &snr, int16_t &code)
{
  shm->exchanges++;
  code = 0; rssi = -70; snr = 8; rlen = 0;
  if (shm->resetIdx < shm->nreset && shm->bFotaReads >= shm->resetAt[shm->resetIdx])
  {
    shm->resetIdx++;
    printf("  >>> POWER CUT (reset) after %u FOTA reads\n", shm->bFotaReads);
    fflush(stdout); _exit(EXIT_RESET);
  }
  for (int i = 0; i < shm->nev; i++)
  {
    Event &e = shm->ev[i];
    if (e.done || shm->exchanges < e.atFotaReads) continue;   // events: by exchange count
    e.done = 1;
    if (e.action == EV_NEW_PACKAGE) { shm->cur = e.param; shm->ready = 1; shm->nfa = 1; shm->seq++; printf("  >>> Device B: new package %d stored (flag set)\n", e.param); }
    if (e.action == EV_UNAVAILABLE) { shm->ready = 0; shm->nfa = 0; printf("  >>> Device B: replacement uploading (no package)\n"); }
    if (e.action == EV_READY_AGAIN) { shm->ready = 1; shm->nfa = 1; shm->seq++; printf("  >>> Device B: replacement done (same package, flag set)\n"); }
  }
  shm->timeMs += 18;
  int lose = (rnd() % 1000) < shm->lossPermille;
  int loseRequest = lose && (rnd() & 1);
  if (loseRequest) { shm->losses++; shm->timeMs += 100; return EXCHANGE_NO_REPLY; }
  uint8_t out[RESPONSE_MAX_BYTES]; RequestInfo info; uint8_t app[15] = {0};
  size_t n = handleRequest(req, len, app, 15, out, info);
  if (info.shouldReply && info.hasAStatus)
  {
    shm->lastAStatus = info.aStatus;
    if (info.aStatus & 1) shm->sawInProgress = 1;
  }
  if (info.shouldReply && info.requestType != TYPE_APP_REQ)
  {
    shm->bFotaReads++;
    if (!isManifestBlock(info.blockIndex) && info.responseType != TYPE_FOTA_REJECT) shm->sawFwRead = 1;
  }
  if (n == 0) { shm->timeMs += 100; return EXCHANGE_NO_REPLY; }
  shm->timeMs += 5 + n / 2;
  if (lose) { shm->losses++; code = -7; return EXCHANGE_RECEIVE_FAILED; }   // CRC error at A
  memcpy(rsp, out, n < max ? n : max); rlen = n;

  // Finished: no FOTA activity for a while (or a hard limit)
  FotaStatus s = Fota_GetStatus(&fotaWork);
  int pending = 0;
  for (int i = 0; i < shm->nev; i++) if (!shm->ev[i].done) pending = 1;
  if (!fotaActive && !pending && (s.state == FOTA_STATE_READY_FOR_TRIAL || s.state == FOTA_STATE_FAILED))
  {
    if (++shm->finishedCycles > 3) { fflush(stdout); _exit(EXIT_DONE); }
  }
  if (shm->exchanges > 40000) { fflush(stdout); _exit(EXIT_TIMEOUT); }
  return EXCHANGE_OK;
}

void setup();
void loop();

static void loadPkg(int i, const char *name)
{
  char p[256]; snprintf(p, sizeof p, "testdata/%s", name);
  FILE *f = fopen(p, "rb");
  if (!f || fread(shm->pkg[i], 1, PKG, f) != PKG) { printf("cannot read %s\n", p); exit(9); }
  fclose(f);
}

int main(int argc, char **argv)
{
  shm = (Shm *)mmap(nullptr, sizeof(Shm), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  memset(shm->flash, 0xFF, FLASH_BYTES);
  shm->rng = 99;
  // argv: package0 [package1 [package2]] then options key=value
  int np = 0;
  for (int i = 1; i < argc; i++)
  {
    if (!strchr(argv[i], '=')) { loadPkg(np++, argv[i]); continue; }
    unsigned a = 0, b = 0, c = 0;
    if (sscanf(argv[i], "loss=%u", &a) == 1) shm->lossPermille = a;
    else if (sscanf(argv[i], "reset=%u", &a) == 1) shm->resetAt[shm->nreset++] = a;
    else if (sscanf(argv[i], "cuterase=%u", &a) == 1) shm->resetAtErase = a;
    else if (sscanf(argv[i], "slotb=%u", &a) == 1) { if (a) scbStub.VTOR = 0x08026000; }
    else if (sscanf(argv[i], "start=%u", &a) == 1) shm->cur = (int)a;
    else if (sscanf(argv[i], "ev=%u,%u,%u", &a, &b, &c) == 3) shm->ev[shm->nev++] = {a, (int)b, (int)c, 0};
  }
  shm->ready = 1; shm->nfa = 1;
  int status;
  while (1)
  {
    pid_t pid = fork();
    if (pid == 0) { setup(); while (1) loop(); }
    waitpid(pid, &status, 0);
    int code = WEXITSTATUS(status);
    if (code == EXIT_RESET) { shm->resets++; shm->finishedCycles = 0; continue; }
    // Final check by a fresh engine instance (like a new boot)
    FotaWorkArea w; Fota_Init(&w); FotaStatus s = Fota_GetStatus(&w);
    int tB = s.targetSlot == 1;
    const uint8_t *img = &shm->pkg[shm->cur][(tB ? 102528 : 0) + 128];
    int imageOk = s.state == FOTA_STATE_READY_FOR_TRIAL
               && memcmp(&shm->flash[tB ? 0x26000 : 0xD000], img, (size_t)s.unitCount * 128) == 0;
    printf("SIM END: exit %d, engine %s %s, image %s, resets %u, exchanges %u, FOTA reads at B %u, "
           "lost %u, A_STATUS last 0x%02X, sim time %u s\n",
           code, Fota_StateText(s.state), Fota_ReasonText(s.reason), imageOk ? "MATCHES package" : "-",
           shm->resets, shm->exchanges, shm->bFotaReads, shm->losses, shm->lastAStatus, (unsigned)(shm->timeMs / 1000));
    return code;
  }
}
