// In the place of NVIDIA's boot program: says what it was given and what is left behind.
#include "../efi.h"
#include "decide.h"

static const guid_t LOADED = {0x5b1b31a1, 0x9562, 0x11d2, {0x8e, 0x3f, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t FILE_SYSTEM = {0x964e5b22, 0x6459, 0x11d2, {0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t GLOBAL = {0x8be4df61, 0x93ca, 0x11d2, {0xaa, 0x0d, 0x00, 0xe0, 0x98, 0x03, 0x2b, 0x8c}};
static const guid_t NVIDIA = {0x781e084c, 0xa330, 0x417c, {0xb6, 0x78, 0x38, 0xe6, 0x96, 0x38, 0x0c, 0xb9}};
static const guid_t OURS = {0xdf67a43f, 0x8b04, 0x47a8, {0xb8, 0x9a, 0x2d, 0x15, 0x4c, 0xb8, 0x8d, 0x6c}};
void *memcpy(void *to, const void *from, u64 size) { volatile u8 *a = to; const u8 *b = from; while (size--) *a++ = *b++; return to; }
void *memset(void *to, int value, u64 size) { volatile u8 *a = to; while (size--) *a++ = (u8)value; return to; }

static void say(system_t *sys, const char *words, u32 value) {
  char line[80] = {0};
  u16 wide[80];
  text_t text = {line, line + 79};
  add(&text, words), add_number(&text, value);
  for (u32 i = 0; i < 80; i++) wide[i] = (u8)line[i];
  sys->out->print(sys->out, wide);
}

status_t efi_main(handle_t self, system_t *sys) {
  loaded_t *own;
  volume_t *volume;
  file_t *root, *file;
  u8 value[64];
  u64 wishes = 0, size = 8, left;
  sys->boot->protocol(self, &LOADED, (void **)&own);
  int disk = !FAILED(sys->boot->protocol(own->device, &FILE_SYSTEM, (void **)&volume)) && !FAILED(volume->open(volume, &root)) &&
             !FAILED(root->open(root, &file, u"\\EFI\\HL\\LAUNCHER.EFI", MODE_READ, 0));
  sys->runtime->get(u"OsIndications", &GLOBAL, 0, &size, &wishes);
  left = 64;
  u32 kind = 0;  // The value for the UEFI: 0 none, 1 as Linux left it, 2 from our program
  if (sys->runtime->get(u"TegraPlatformCompatSpec", &NVIDIA, 0, &left, value) == OK) kind = value[5] == '0' ? 2 : 1;
  left = 64;
  int tries = sys->runtime->get(u"HlFirmwareTries", &OURS, 0, &left, value) != NOT_FOUND;
  static const u16 given[] = u"options-of-the-boot-order";
  int whole = own->options && own->options_size == sizeof(given) && same(own->options, given, sizeof(given));
  say(sys, "LAUNCHER disk=", (u32)disk), say(sys, " options=", whole ? own->options_size : 0), say(sys, " wishes=", (u32)wishes);
  say(sys, " board=", kind), say(sys, " tries=", (u32)tries);
  static u64 buffer[128];
  u32 files = 0;
  if (disk && !FAILED(root->open(root, &file, u"\\EFI\\UpdateCapsule", MODE_READ, 0)))
    for (left = sizeof(buffer); !FAILED(file->read(file, &left, buffer)) && left; left = sizeof(buffer)) files++;
  say(sys, " folder=", files), sys->out->print(sys->out, u"\r\n");
  return own->options_size ? OK : NOT_FOUND;
}
