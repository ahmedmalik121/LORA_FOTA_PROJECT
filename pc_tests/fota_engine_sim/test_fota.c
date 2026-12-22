/* =====================================================================================
 * test_fota.c  -  PC tests of the FOTA engine on the STM32WL flash model
 *
 * Usage: test_fota <testdata folder> [quick]
 *   Part 1: functional tests (V1.19 FOTA-002..011, T-11, T-12, T-15, B.5)
 *   Part 2: power cut at EVERY flash operation of a full download, 3 cut variants
 *   Part 3: random multiple power cuts per download
 * Each check prints PASS/FAIL; the exit code is the number of failures.
 * ===================================================================================== */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fota_engine.h"
#include "flash_sim.h"

#define PACKAGE_BYTES  205056u
#define REGION_BYTES   102528u
#define BLOCK_BYTES    64u

static const char *dataDir;
static FotaWorkArea work;
static jmp_buf resetPoint;
static int failures = 0;
static int checks = 0;
static int quiet = 0;              /* power-cut loops: print only failures */

void flashSimCut(void) { longjmp(resetPoint, 1); }

static void check(int ok, const char *name)
{
  checks++;
  if (!ok) failures++;
  if (!ok || !quiet) printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
}

static uint8_t *loadPackage(const char *name)
{
  char path[512];
  FILE *f;
  uint8_t *data = (uint8_t *)malloc(PACKAGE_BYTES);
  snprintf(path, sizeof(path), "%s/%s", dataDir, name);
  f = fopen(path, "rb");
  if (!f || fread(data, 1, PACKAGE_BYTES, f) != PACKAGE_BYTES)
  {
    printf("cannot read %s\n", path);
    exit(99);
  }
  fclose(f);
  return data;
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t slotAddr(uint8_t slot) { return slot ? FOTA_SLOT_B_ADDR : FOTA_SLOT_A_ADDR; }
static const uint8_t *region(const uint8_t *pkg, uint8_t slot) { return pkg + (slot ? REGION_BYTES : 0u); }
static uint16_t unitsOf(const uint8_t *pkg, uint8_t slot) { return get16(region(pkg, slot) + FOTA_MANIFEST_POS_COUNT); }

/* Image of the target slot in flash equals the package image for the first `units` units */
static int flashHasImage(const uint8_t *pkg, uint8_t slot, uint32_t units)
{
  return memcmp(flashSimMemory(slotAddr(slot)), region(pkg, slot) + FOTA_MANIFEST_BYTES,
                units * FOTA_UNIT_BYTES) == 0;
}

/* "Reset" of Device A: RAM is garbage, the engine starts again from flash */
static void reboot(void)
{
  memset(&work, 0xA5, sizeof(work));
  Fota_Init(&work);
}

static void freshDevice(uint8_t runningSlot)
{
  flashSimReset();
  flashSimSetRunningSlot(runningSlot);
  reboot();
}

static FotaResult submit(const uint8_t *pkg, uint16_t block)
{
  return Fota_SubmitUnit(&work, block, pkg + (uint32_t)block * BLOCK_BYTES, FOTA_UNIT_BYTES);
}

/* What the application does: follow GetStatus / result until ready or failed.
   lastCommitted is updated after every result (for the power-cut checks). */
static uint16_t lastCommitted = 0;
static uint32_t submissions = 0;

static uint8_t runDownload(const uint8_t *pkg)
{
  FotaStatus s = Fota_GetStatus(&work);
  uint8_t kind = s.nextKind;
  uint8_t may = s.mayRequest;
  uint16_t block = s.nextBlock;
  uint8_t state = s.state;
  while (1)
  {
    if (state == FOTA_STATE_READY_FOR_TRIAL || state == FOTA_STATE_FAILED) return state;
    if (!may || kind == FOTA_NEXT_NONE)
    {
      flashSimSetEnergy(1);
      s = Fota_GetStatus(&work);
      kind = s.nextKind; may = s.mayRequest; block = s.nextBlock; state = s.state;
      if (!may) return state;
      continue;
    }
    FotaResult r = submit(pkg, block);
    submissions++;
    lastCommitted = r.committedPages;
    kind = r.nextKind; may = r.mayRequest; block = r.nextBlock;
    if (r.code == FOTA_RESULT_READY_FOR_TRIAL) return FOTA_STATE_READY_FOR_TRIAL;
    if (r.code == FOTA_RESULT_FAILED) return FOTA_STATE_FAILED;
    if (r.code == FOTA_RESULT_REJECTED) return 0xEE;            /* must never happen here */
    state = FOTA_STATE_FIRMWARE_NEEDED;
  }
}

/* ================================================================ part 1 */

static void testHappyPath(const char *file, uint8_t running, const char *name)
{
  char text[200];
  uint8_t *pkg = loadPackage(file);
  uint8_t target = (uint8_t)(1u - running);
  uint16_t units = unitsOf(pkg, target);
  FotaStatus s;
  freshDevice(running);
  s = Fota_GetStatus(&work);
  snprintf(text, sizeof(text), "%s: idle status asks for manifest block %u", name,
           target ? FOTA_SLOT_B_MANIFEST_BLOCK : FOTA_SLOT_A_MANIFEST_BLOCK);
  check(s.state == FOTA_STATE_IDLE && s.nextKind == FOTA_NEXT_MANIFEST && s.mayRequest
        && s.nextBlock == (target ? FOTA_SLOT_B_MANIFEST_BLOCK : FOTA_SLOT_A_MANIFEST_BLOCK), text);
  submissions = 0;
  snprintf(text, sizeof(text), "%s: %u units -> READY_FOR_TRIAL, slot %c holds the image, %u submissions",
           name, units, target ? 'B' : 'A', units + 1u);
  check(runDownload(pkg) == FOTA_STATE_READY_FOR_TRIAL && flashHasImage(pkg, target, units)
        && submissions == units + 1u, text);
  check(memcmp(flashSimMemory(slotAddr(running)), (uint8_t[8]){0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}, 8) == 0,
        "    running slot untouched (still erased in the model)");
  reboot();
  s = Fota_GetStatus(&work);
  check(s.state == FOTA_STATE_READY_FOR_TRIAL && s.unitCount == units, "    after reset: still READY_FOR_TRIAL");
  free(pkg);
}

static void testManifestRejections(void)
{
  static const struct { const char *file; uint8_t reason; } cases[] = {
    {"bad_manifest_B.bin", FOTA_REASON_SIGNATURE},
    {"bad_unsigned_B.bin", FOTA_REASON_SIGNATURE},
    {"bad_key.bin",        FOTA_REASON_SIGNATURE},
    {"bad_padding_B.bin",  FOTA_REASON_PADDING},
    {"bad_slot.bin",       FOTA_REASON_EXEC_ADDRESS},
    {"bad_hw.bin",         FOTA_REASON_HARDWARE_ID},
    {"bad_security.bin",   FOTA_REASON_SECURITY_VERSION},
  };
  size_t i;
  for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
  {
    char text[200];
    uint8_t *pkg = loadPackage(cases[i].file);
    FotaResult r;
    freshDevice(0);
    r = submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);
    snprintf(text, sizeof(text), "%s rejected at the manifest: %s, no request allowed, no flash write",
             cases[i].file, Fota_ReasonText(cases[i].reason));
    check(r.code == FOTA_RESULT_FAILED && r.reason == cases[i].reason && !r.mayRequest
          && r.nextKind == FOTA_NEXT_NONE && flashSimOperations() == 0, text);
    free(pkg);
  }
  {
    uint8_t *pkg = loadPackage("bad_image_B.bin");
    FotaStatus s;
    freshDevice(0);
    check(runDownload(pkg) == FOTA_STATE_FAILED && work.reason == FOTA_REASON_IMAGE_HASH,
          "bad_image_B.bin: manifest OK, download done, final SHA-256 -> FAILED IMAGE_HASH");
    reboot();
    s = Fota_GetStatus(&work);
    check(s.state == FOTA_STATE_FAILED && s.reason == FOTA_REASON_IMAGE_HASH,
          "    after reset: FAILED IMAGE_HASH kept (never READY)");
    free(pkg);
    pkg = loadPackage("pkg_small.bin");
    {
      FotaResult r = submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);   /* new package: app re-reads manifest */
      check(r.code == FOTA_RESULT_ACCEPTED && r.committedPages == 0 && r.nextBlock == 1604
            && runDownload(pkg) == FOTA_STATE_READY_FOR_TRIAL && flashHasImage(pkg, 1, unitsOf(pkg, 1)),
            "    then the good package's manifest starts fresh at 1604 and completes");
    }
    free(pkg);
  }
}

static void testUnitHandling(void)
{
  uint8_t *pkg = loadPackage("pkg_small.bin");
  FotaResult r;
  FotaStatus s;
  uint16_t i;
  freshDevice(0);

  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK);
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_WRONG_STATE && r.nextKind == FOTA_NEXT_MANIFEST,
        "firmware before manifest -> REJECTED WRONG_STATE, next = manifest");
  r = Fota_SubmitUnit(&work, FOTA_SLOT_B_MANIFEST_BLOCK, pkg + REGION_BYTES, 64);
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_BAD_LENGTH, "64-byte unit -> REJECTED BAD_LENGTH");
  r = submit(pkg, FOTA_SLOT_A_MANIFEST_BLOCK);
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_WRONG_STATE,
        "manifest of the running slot (block 0) is not the target manifest -> REJECTED");
  r = submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);
  check(r.code == FOTA_RESULT_ACCEPTED && r.nextKind == FOTA_NEXT_FIRMWARE && r.nextBlock == FOTA_SLOT_B_FIRST_FW_BLOCK,
        "slot B manifest -> ACCEPTED, next = firmware block 1604");
  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK + 1);
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_BAD_BLOCK && r.nextBlock == 1604,
        "odd block 1605 -> REJECTED BAD_BLOCK, next stays 1604");
  r = submit(pkg, FOTA_SLOT_A_FIRST_FW_BLOCK);
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_BAD_BLOCK, "slot A firmware block 2 -> REJECTED BAD_BLOCK");
  r = submit(pkg, (uint16_t)(FOTA_SLOT_B_FIRST_FW_BLOCK + 2u * 75u));
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_BAD_BLOCK,
        "block after the last unit (filler) -> REJECTED BAD_BLOCK");
  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK + 2);
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_OUT_OF_ORDER && r.nextBlock == 1604,
        "unit 1 before unit 0 -> REJECTED OUT_OF_ORDER, next stays 1604");
  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK);
  check(r.code == FOTA_RESULT_ACCEPTED && r.nextBlock == 1606, "unit 0 -> ACCEPTED, next 1606");
  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK);
  check(r.code == FOTA_RESULT_DUPLICATE && r.nextBlock == 1606, "unit 0 again -> DUPLICATE, next still 1606");
  for (i = 1; i < 20; i++) r = submit(pkg, (uint16_t)(FOTA_SLOT_B_FIRST_FW_BLOCK + 2u * i));
  check(r.code == FOTA_RESULT_ACCEPTED && r.committedPages == 1 && r.nextBlock == 1644,
        "20 units -> 1 page committed, 4 units buffered, next 1644");
  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK + 10);
  check(r.code == FOTA_RESULT_DUPLICATE && r.committedPages == 1, "unit 5 (committed page) again -> DUPLICATE");
  s = Fota_GetStatus(&work);
  check(s.state == FOTA_STATE_FIRMWARE_NEEDED && s.unitsStored == 20 && s.unitCount == 75 && s.totalPages == 5
        && s.firmwareRevision == 1, "status: FIRMWARE_NEEDED, 20/75 units, 5 pages, revision 1");

  /* Same manifest again (New Firmware Available rose, same package): buffer kept */
  r = submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);
  check(r.code == FOTA_RESULT_ACCEPTED && r.nextBlock == 1644 && r.committedPages == 1,
        "same manifest re-read mid-transfer -> continue at 1644, buffered units kept");

  /* Reset in a partly filled page: lose only the buffered units (ERR-004, B.5) */
  reboot();
  s = Fota_GetStatus(&work);
  check(s.state == FOTA_STATE_MANIFEST_NEEDED && s.committedPages == 1 && s.nextKind == FOTA_NEXT_MANIFEST
        && s.nextBlock == 1602, "reset with 4 buffered units -> MANIFEST_NEEDED, 1 page committed");
  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK + 32);
  check(r.code == FOTA_RESULT_REJECTED && r.reason == FOTA_REASON_WRONG_STATE, "    firmware before re-reading the manifest -> REJECTED");
  r = submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);
  check(r.code == FOTA_RESULT_ACCEPTED && r.nextBlock == 1604 + 32,
        "    same manifest -> resume at first firmware block + 32 x 1 = 1636");

  /* A tampered manifest arrives (package replaced by a bad one): checkpoint kept */
  {
    uint8_t *bad = loadPackage("bad_unsigned_B.bin");
    r = submit(bad, FOTA_SLOT_B_MANIFEST_BLOCK);
    check(r.code == FOTA_RESULT_FAILED && r.reason == FOTA_REASON_SIGNATURE, "tampered manifest mid-transfer -> FAILED SIGNATURE");
    r = submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);
    check(r.code == FOTA_RESULT_ACCEPTED && r.nextBlock == 1636, "    good manifest again -> resume at 1636 (checkpoint not lost)");
    free(bad);
  }

  /* A different verified manifest: fresh start (FOTA-008) */
  {
    uint8_t *r2 = loadPackage("pkg_small_r2.bin");
    r = submit(r2, FOTA_SLOT_B_MANIFEST_BLOCK);
    check(r.code == FOTA_RESULT_ACCEPTED && r.committedPages == 0 && r.nextBlock == 1604,
          "different verified manifest (revision 2) -> fresh start at 1604");
    check(runDownload(r2) == FOTA_STATE_READY_FOR_TRIAL && flashHasImage(r2, 1, 75),
          "    revision 2 completes, slot B holds revision 2");
    free(r2);
  }
  r = submit(pkg, FOTA_SLOT_B_FIRST_FW_BLOCK);
  check(r.code == FOTA_RESULT_REJECTED && r.nextKind == FOTA_NEXT_NONE && !r.mayRequest,
        "firmware after READY_FOR_TRIAL -> REJECTED, no request allowed");
  free(pkg);
}

static void testPause(void)
{
  uint8_t *pkg = loadPackage("pkg_small.bin");
  FotaResult r;
  FotaStatus s;
  uint16_t i;
  freshDevice(0);
  submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);
  for (i = 0; i < 15; i++) submit(pkg, (uint16_t)(1604 + 2u * i));
  flashSimSetEnergy(0);
  r = submit(pkg, 1604 + 30);
  check(r.code == FOTA_RESULT_PAUSED && r.reason == FOTA_REASON_ENERGY && !r.mayRequest && r.nextBlock == 1634,
        "16th unit with low energy -> PAUSED, not stored, no request, next kept 1634");
  s = Fota_GetStatus(&work);
  check(s.state == FOTA_STATE_PAUSED && !s.mayRequest && s.committedPages == 0, "    status PAUSED, nothing committed");
  flashSimSetEnergy(1);
  s = Fota_GetStatus(&work);
  check(s.state == FOTA_STATE_FIRMWARE_NEEDED && s.mayRequest && s.nextBlock == 1634, "    energy back -> FIRMWARE_NEEDED, 1634");
  r = submit(pkg, 1604 + 30);
  check(r.code == FOTA_RESULT_ACCEPTED && r.committedPages == 1, "    16th unit again -> page committed");
  check(runDownload(pkg) == FOTA_STATE_READY_FOR_TRIAL && flashHasImage(pkg, 1, 75), "    download completes");
  free(pkg);
}

static void testJournalEndurance(void)
{
  uint8_t *pkg = loadPackage("pkg_full.bin");
  freshDevice(0);
  check(runDownload(pkg) == FOTA_STATE_READY_FOR_TRIAL && flashHasImage(pkg, 1, 800),
        "full 100 KiB image (800 units, 50 pages) -> READY_FOR_TRIAL");
  reboot();
  check(Fota_GetStatus(&work).state == FOTA_STATE_READY_FOR_TRIAL, "    after reset: READY (journal page switches OK)");
  printf("      journal erases in one full update: page 0 = %u, page 1 = %u (51 records, 12 per page)\n",
         flashSimEraseCount(FOTA_JOURNAL_ADDR), flashSimEraseCount(FOTA_JOURNAL_ADDR + FOTA_FLASH_PAGE_BYTES));
  free(pkg);
}

static void testSilentFlashFaults(void)
{
  uint8_t *pkg = loadPackage("pkg_small.bin");
  uint32_t opsBefore;
  freshDevice(0);
  submit(pkg, FOTA_SLOT_B_MANIFEST_BLOCK);
  opsBefore = flashSimOperations();
  flashSimSetFaultOnce(opsBefore + 2u + 100u);   /* page 0: erase, then double word 100 */
  check(runDownload(pkg) == FOTA_STATE_READY_FOR_TRIAL && flashHasImage(pkg, 1, 75),
        "one silent bit error while programming a page -> read-back finds it, page rewritten, image OK");
  freshDevice(0);
  flashSimSetBadPage(FOTA_SLOT_B_ADDR + 2u * FOTA_FLASH_PAGE_BYTES);
  check(runDownload(pkg) == FOTA_STATE_FAILED && work.reason == FOTA_REASON_FLASH_ERROR
        && work.committedPages == 2,
        "page with a stuck bit -> 2 attempts fail -> FAILED FLASH_ERROR at page 2 (never READY)");
  reboot();
  check(Fota_GetStatus(&work).state == FOTA_STATE_FAILED, "    after reset: FAILED kept");
  free(pkg);
}

/* ================================================================ part 2 and 3 */

typedef struct { uint32_t runs, cutsBefore, recoveredSame, recoveredPlusOne; } CutStats;

/* After a cut: reboot and check the recovery invariants */
static int checkRecovery(const uint8_t *pkg, uint8_t target, uint16_t committedBefore, CutStats *st)
{
  FotaStatus s;
  int ok;
  flashSimSetCut(0, CUT_BEFORE);
  reboot();
  s = Fota_GetStatus(&work);
  ok = (s.state == FOTA_STATE_IDLE || s.state == FOTA_STATE_MANIFEST_NEEDED
        || s.state == FOTA_STATE_READY_FOR_TRIAL)
    && (s.committedPages == committedBefore || s.committedPages == committedBefore + 1u)
    && flashHasImage(pkg, target, (uint32_t)s.committedPages * FOTA_UNITS_PER_PAGE > unitsOf(pkg, target)
                                   ? unitsOf(pkg, target) : (uint32_t)s.committedPages * FOTA_UNITS_PER_PAGE);
  if (s.state == FOTA_STATE_MANIFEST_NEEDED || s.state == FOTA_STATE_READY_FOR_TRIAL) ok = ok && s.nextBlock
      == (s.state == FOTA_STATE_READY_FOR_TRIAL ? 0 : (target ? FOTA_SLOT_B_MANIFEST_BLOCK : FOTA_SLOT_A_MANIFEST_BLOCK));
  if (s.committedPages == committedBefore) st->recoveredSame++; else st->recoveredPlusOne++;
  lastCommitted = s.committedPages;          /* the durable value from now on */
  return ok;
}

static void testSingleCuts(const char *file, uint8_t running, uint32_t stride)
{
  char text[200];
  uint8_t *pkg = loadPackage(file);
  uint8_t target = (uint8_t)(1u - running);
  uint16_t units = unitsOf(pkg, target);
  uint32_t totalOps, op;
  volatile int variant;
  CutStats st = {0, 0, 0, 0};
  int allOk = 1;

  freshDevice(running);
  runDownload(pkg);
  totalOps = flashSimOperations();

  quiet = 1;
  for (op = 1; op <= totalOps; op += stride)
  {
    for (variant = CUT_BEFORE; variant <= CUT_AFTER; variant++)
    {
      int ok = 1;
      freshDevice(running);
      flashSimSetCut(op, variant);
      lastCommitted = 0;
      st.runs++;
      if (setjmp(resetPoint) == 0)
      {
        runDownload(pkg);
        ok = 0;                                  /* the cut must have happened */
      }
      else
      {
        ok = checkRecovery(pkg, target, lastCommitted, &st);
        ok = ok && runDownload(pkg) == FOTA_STATE_READY_FOR_TRIAL && flashHasImage(pkg, target, units);
      }
      if (!ok)
      {
        printf("FAIL  %s: cut at operation %u, variant %d\n", file, op, variant);
        allOk = 0;
        failures++;
      }
    }
  }
  quiet = 0;
  snprintf(text, sizeof(text),
           "%s (running %c): cut at every %s of %u flash operations x 3 variants = %u runs; "
           "each recovers (same checkpoint %u / next %u) and completes with the right image",
           file, running ? 'B' : 'A', stride == 1 ? "one" : "stride", totalOps, st.runs,
           st.recoveredSame, st.recoveredPlusOne);
  check(allOk, text);
  free(pkg);
}

static void testMultiCuts(const char *file, uint32_t runs, uint32_t maxCuts)
{
  char text[200];
  uint8_t *pkg = loadPackage(file);
  uint16_t units = unitsOf(pkg, 1);
  uint32_t totalOps, run;
  CutStats st = {0, 0, 0, 0};
  int allOk = 1;
  uint32_t seed = 7;

  freshDevice(0);
  runDownload(pkg);
  totalOps = flashSimOperations();
  quiet = 1;
  for (run = 0; run < runs; run++)
  {
    uint32_t cuts = 1u + (uint32_t)(rand() % (int)maxCuts);
    volatile uint32_t c;
    volatile int ok = 1;
    flashSimSeed(seed++);
    freshDevice(0);
    lastCommitted = 0;
    for (c = 0; c < cuts && ok; c++)
    {
      uint32_t at = flashSimOperations() + 1u + (uint32_t)(rand() % (int)(totalOps / 2u + 1u));
      flashSimSetCut(at, rand() % 3);
      if (setjmp(resetPoint) == 0)
      {
        uint8_t end = runDownload(pkg);
        flashSimSetCut(0, CUT_BEFORE);
        ok = end == FOTA_STATE_READY_FOR_TRIAL;
        break;                                   /* finished before this cut point */
      }
      ok = checkRecovery(pkg, 1, lastCommitted, &st);
      st.runs++;
    }
    if (ok && Fota_GetStatus(&work).state != FOTA_STATE_READY_FOR_TRIAL)
    {
      ok = runDownload(pkg) == FOTA_STATE_READY_FOR_TRIAL;
    }
    ok = ok && flashHasImage(pkg, 1, units);
    if (!ok)
    {
      printf("FAIL  multi-cut run %u\n", run);
      allOk = 0;
      failures++;
    }
  }
  quiet = 0;
  snprintf(text, sizeof(text), "%s: %u downloads with 1..%u random power cuts each (%u cuts in total), all complete correctly",
           file, runs, maxCuts, st.runs);
  check(allOk, text);
  free(pkg);
}

int main(int argc, char **argv)
{
  int quick = argc > 2 && strcmp(argv[2], "quick") == 0;
  if (argc < 2)
  {
    printf("usage: test_fota <testdata folder> [quick]\n");
    return 99;
  }
  dataDir = argv[1];
  srand(1);

  printf("==== PART 1: functional tests ====\n");
  testHappyPath("pkg_small.bin", 0, "running A, 75 units");
  testHappyPath("pkg_small.bin", 1, "running B, 75 units (same package, B.5)");
  testHappyPath("pkg_tiny.bin", 0, "tiny image, 2 units");
  testHappyPath("pkg_510.bin", 0, "slot_test builds, 510 units");
  testManifestRejections();
  testUnitHandling();
  testPause();
  testJournalEndurance();
  testSilentFlashFaults();

  printf("==== PART 2: one power cut at every flash operation ====\n");
  testSingleCuts("pkg_small.bin", 0, 1);
  testSingleCuts("pkg_tiny.bin", 1, 1);
  testSingleCuts("pkg_510.bin", 0, quick ? 97 : 1);

  printf("==== PART 3: several random power cuts per download ====\n");
  testMultiCuts("pkg_small.bin", quick ? 300 : 3000, 5);
  testMultiCuts("pkg_510.bin", quick ? 50 : 300, 8);

  printf("\n%d checks, %d failures\n%s\n", checks, failures, failures ? "SOME FAILED" : "ALL PASSED");
  return failures;
}
