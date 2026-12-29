// What to do with a board, and the helpers that need no firmware. test_jetson_firmware.py builds this part for the computer as well.
#pragma once
#include "efi.h"
#include "capsules.h"

enum { STATE_READY, STATE_UPDATE, STATE_REFUSED };
enum { WHY_NONE, WHY_VERSION, WHY_RANGE, WHY_BOARD, WHY_OTHER, WHY_LOWEST, WHY_TRIES, WHY_FILE, WHY_DISK, WHY_SETTING, WHY_CARRIER, WHY_DISKS, WHY_BUSY };
static const char *const STATES[] = {"ready", "updating", "refused"};
static const char *const REASONS[] = {"", "version-unknown", "version-other", "board-unknown", "board-other", "not-allowed", "gave-up",
                                      "file", "disk", "setting", "carrier-other", "other-disk", "other-update"};
#define TRIES 3

// Kept on the board, for each file on its own: a board that falls back to its other half must not start again at zero.
// Stays on the board. Of a fixed size, so that an SSD with more update files one day can still read what this one has left.
typedef struct { u8 disk[8]; u32 count[8]; } tries_t;
_Static_assert(CAPSULES <= 8 && sizeof(tries_t) == 40, "the stored form");
typedef struct {
  u32 version, lowest, last_version, last_status;  // Version 0: not known
  char board[10];  // "3767-0005", or empty
  u32 trouble;     // Why no update can be asked for although the board is right, or 0
  tries_t tries;
  u8 disk[8];
} facts_t;
typedef struct { u32 state, why, capsule; } plan_t;

static int same(const void *a, const void *b, u64 size) {
  const u8 *x = a, *y = b;
  while (size--)
    if (*x++ != *y++) return 0;
  return 1;
}

static u32 tried(const facts_t *facts, u32 capsule) { return same(facts->tries.disk, facts->disk, 8) ? facts->tries.count[capsule] : 0; }

static plan_t refuse(u32 why) { return (plan_t){STATE_REFUSED, why, 0}; }

// Only what is known to be right is written. Everything else starts as it would without this program.
static plan_t decide(const facts_t *facts) {
  if (!facts->version) return refuse(WHY_VERSION);
  if (facts->version >= ENOUGH) return (plan_t){STATE_READY, WHY_NONE, 0};
  if (facts->version < OLDEST || facts->version > NEWEST) return refuse(WHY_RANGE);
  if (!facts->board[0]) return refuse(WHY_BOARD);
  if (!same(facts->board, BOARD, sizeof(BOARD))) return refuse(WHY_OTHER);
  if (facts->trouble) return refuse(facts->trouble);
  u32 capsule = 0;
  while (capsule < CAPSULES - 1 && facts->version >= capsules[capsule].version) capsule++;
  if (capsules[capsule].version < facts->lowest) return refuse(WHY_LOWEST);
  if (tried(facts, capsule) >= TRIES) return refuse(WHY_TRIES);
  return (plan_t){STATE_UPDATE, WHY_NONE, capsule};
}

// "699-13767-0005-300 K.2" as it is in the module. A maker's own number has another form, and its fields mean something else.
static int board_name(const char *part, char out[10]) {
  static const u8 digits[] = {5, 6, 7, 8, 10, 11, 12, 13};
  out[0] = 0;
  if (!same(part, "699-", 4) || part[9] != '-' || (part[14] != '-' && part[14] != ' ' && part[14])) return 0;
  for (u32 i = 0; i < 8; i++)
    if (part[digits[i]] < '0' || part[digits[i]] > '9') return 0;
  for (u32 i = 0; i < 4; i++) out[i] = part[5 + i], out[5 + i] = part[10 + i];
  out[4] = '-', out[9] = 0;
  return 1;
}

// Whether NVIDIA's own name of the board, which its Linux stores for the UEFI, is that of the developer kit, of any revision. Another
// maker's Linux stores the name of that maker's board.
static int kit_name(const char *value, u64 size) {
  static const char kit[] = "-jetson-orin-nano-devkit";
  const u64 length = sizeof(kit) - 1;
  for (u64 at = 0; at + length <= size; at++)
    if (same(value + at, kit, length)) return at + length == size || value[at + length] == '-' || !value[at + length];
  return 0;
}

// ---- Text

typedef struct { char *at, *end; } text_t;

// Not inline: the text stays readable in the program, so that a test can tell which source it was built from.
__attribute__((noinline)) static void add(text_t *text, const char *words) {
  while (*words && text->at < text->end) *text->at++ = *words++;
}

static void add_number(text_t *text, u32 value) {
  char digits[11];
  u32 at = 10;
  digits[10] = 0;
  do digits[--at] = '0' + value % 10; while (value /= 10);
  add(text, digits + at);
}

static void add_version(text_t *text, u32 version) {
  add_number(text, version >> 16), add(text, "."), add_number(text, version >> 8 & 255), add(text, "."), add_number(text, version & 255);
}

#define STATUS_BLOCK 512
// Fixed size, so that the file never grows. The comma reads it (jetson_firmware.py). No serial number: the owner may send it to others.
static void describe(char block[STATUS_BLOCK], const facts_t *facts, const plan_t *plan) {
  text_t text = {block, block + STATUS_BLOCK - 1};
  for (u32 i = 0; i < STATUS_BLOCK; i++) block[i] = i == STATUS_BLOCK - 1 ? '\n' : ' ';
  add(&text, "HL1\nprogram=" SOURCE "\nstate="), add(&text, STATES[plan->state]);
  add(&text, "\nreason="), add(&text, REASONS[plan->why]);
  add(&text, "\nfirmware="), add_version(&text, facts->version);
  add(&text, "\nboard="), add(&text, facts->board);
  add(&text, "\ntarget=");
  if (plan->state == STATE_UPDATE) {
    add_version(&text, capsules[plan->capsule].version);
    add(&text, "\ntry="), add_number(&text, tried(facts, plan->capsule) + 1);
  } else if (plan->state == STATE_READY) {
    add(&text, "\ntry="), add_number(&text, tried(facts, CAPSULES - 1));  // Not 0: this SSD has updated this very board.
  }
  add(&text, "\nlast="), add_version(&text, facts->last_version), add(&text, ":"), add_number(&text, facts->last_status);
  add(&text, "\nend\n");
}

// ---- SHA-256 (FIPS 180-4)

typedef struct { u32 state[8]; u64 size; u8 block[64]; } sha_t;

static u32 rotate(u32 x, u32 n) { return x >> n | x << (32 - n); }

static void sha_block(u32 *state, const u8 *data) {
  static const u32 k[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be,
    0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa,
    0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85,
    0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
    0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f,
    0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
  u32 w[64], v[8];
  for (u32 i = 0; i < 16; i++) w[i] = (u32)data[4 * i] << 24 | (u32)data[4 * i + 1] << 16 | (u32)data[4 * i + 2] << 8 | data[4 * i + 3];
  for (u32 i = 16; i < 64; i++)
    w[i] = w[i - 16] + w[i - 7] + (rotate(w[i - 15], 7) ^ rotate(w[i - 15], 18) ^ w[i - 15] >> 3) +
           (rotate(w[i - 2], 17) ^ rotate(w[i - 2], 19) ^ w[i - 2] >> 10);
  for (u32 i = 0; i < 8; i++) v[i] = state[i];
  for (u32 i = 0; i < 64; i++) {
    u32 a = v[7] + (rotate(v[4], 6) ^ rotate(v[4], 11) ^ rotate(v[4], 25)) + ((v[4] & v[5]) ^ (~v[4] & v[6])) + k[i] + w[i];
    u32 b = (rotate(v[0], 2) ^ rotate(v[0], 13) ^ rotate(v[0], 22)) + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
    v[7] = v[6], v[6] = v[5], v[5] = v[4], v[4] = v[3] + a, v[3] = v[2], v[2] = v[1], v[1] = v[0], v[0] = a + b;
  }
  for (u32 i = 0; i < 8; i++) state[i] += v[i];
}

static void sha_begin(sha_t *sha) {
  static const u32 start[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  for (u32 i = 0; i < 8; i++) sha->state[i] = start[i];
  sha->size = 0;
}

static void sha_add(sha_t *sha, const u8 *data, u64 size) {
  while (size) {
    u32 used = sha->size & 63;
    if (!used && size >= 64) {
      sha_block(sha->state, data);
      sha->size += 64, data += 64, size -= 64;
      continue;
    }
    sha->block[used] = *data++;
    sha->size++, size--;
    if (used == 63) sha_block(sha->state, sha->block);
  }
}

static void sha_end(sha_t *sha, u8 out[32]) {
  u64 bits = sha->size * 8;
  u8 byte = 0x80;
  do sha_add(sha, &byte, 1), byte = 0; while ((sha->size & 63) != 56);
  for (u32 i = 0; i < 8; i++) byte = (u8)(bits >> (56 - 8 * i)), sha_add(sha, &byte, 1);
  for (u32 i = 0; i < 32; i++) out[i] = (u8)(sha->state[i / 4] >> (24 - 8 * (i % 4)));
}
