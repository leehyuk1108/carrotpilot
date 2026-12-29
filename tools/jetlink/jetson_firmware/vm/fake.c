// Plays an old Jetson in a virtual machine, whose own UEFI has nothing of NVIDIA. It starts first, gives the SSD's boot program what
// the firmware of a Jetson would, and does on the next start what that firmware would do with a requested update, except that nothing
// but a number is written. Checked against edk2-nvidia r35.3.1-updates. Started by run.py.
#include "../efi.h"
#include "decide.h"

typedef struct { u32 version, lowest, flags; char part[32], carrier[32]; } scene_t;
enum { NO_TABLE = 1, NO_MODULE = 2, FAILS = 4, POWER_CUT = 8, SUPER = 16, NO_BOARD_VALUE = 32, LEFTOVER = 64, FALLS_BACK = 128,
       UNSUPPORTED = 256, OTHER_BOARD = 512, OTHER_TRIES = 1024, LINUX_FAILS = 2048 };
static const guid_t LOADED = {0x5b1b31a1, 0x9562, 0x11d2, {0x8e, 0x3f, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t DEVICE_PATH = {0x09576e91, 0x6d3f, 0x11d2, {0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t FILE_SYSTEM = {0x964e5b22, 0x6459, 0x11d2, {0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t GLOBAL = {0x8be4df61, 0x93ca, 0x11d2, {0xaa, 0x0d, 0x00, 0xe0, 0x98, 0x03, 0x2b, 0x8c}};
static const guid_t RESOURCES = {0xb122a263, 0x3661, 0x4f68, {0x99, 0x29, 0x78, 0xf8, 0xb0, 0xd6, 0x21, 0x80}};
static const guid_t NVIDIA = {0x781e084c, 0xa330, 0x417c, {0xb6, 0x78, 0x38, 0xe6, 0x96, 0x38, 0x0c, 0xb9}};
static const guid_t NVIDIA_FIRMWARE = {0xbf0d4599, 0x20d4, 0x414e, {0xb2, 0xc5, 0x35, 0x95, 0xb1, 0xcd, 0xa4, 0x02}};
static const guid_t NVIDIA_MODULE = {0x3f465b0c, 0x05c4, 0x418b, {0xa2, 0x51, 0xc7, 0x55, 0xb0, 0xbc, 0x6f, 0xd7}};
static const guid_t NVIDIA_CARRIER = {0x69947f28, 0x0dd1, 0x4635, {0xbb, 0xe9, 0x04, 0xb1, 0xe5, 0x34, 0x76, 0x9c}};
static const guid_t BOOT_PARTITION = {0xc12a7328, 0xf81f, 0x11d2, {0xba, 0x4b, 0x00, 0xa0, 0xc9, 0x3e, 0xc9, 0x3b}};
static const guid_t OURS = {0xdf67a43f, 0x8b04, 0x47a8, {0xb8, 0x9a, 0x2d, 0x15, 0x4c, 0xb8, 0x8d, 0x6c}};
static const guid_t FAKE = {0x1f0c2b5e, 0x77aa, 0x4d3c, {0x90, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77}};
static system_t *sys;
static boot_t *boot;
static runtime_t *rt;
static void (*real_reset)(u32, status_t, u64, void *);

void *memcpy(void *to, const void *from, u64 size) { volatile u8 *a = to; const u8 *b = from; while (size--) *a++ = *b++; return to; }
void *memset(void *to, int value, u64 size) { volatile u8 *a = to; while (size--) *a++ = (u8)value; return to; }

static void say(const char *words) {
  u16 line[200];
  u32 at = 0;
  for (; *words && at < 196; words++) {
    if (*words == '\n') line[at++] = '\r';
    line[at++] = (u8)*words;
  }
  line[at] = 0;
  sys->out->print(sys->out, line);
}

static void say_number(const char *words, u32 value) {
  char line[80] = {0};
  text_t text = {line, line + 79};
  add(&text, words), add_number(&text, value);
  say(line);
}

static void say_version(const char *words, u32 value) {
  char line[80] = {0};
  text_t text = {line, line + 79};
  add(&text, words), add_version(&text, value), add(&text, "\n");
  say(line);
}

static status_t get(const u16 *name, const guid_t *vendor, void *value, u64 size) { return rt->get(name, vendor, 0, &size, value); }

static status_t (*real_get)(const u16 *, const guid_t *, u32 *, u64 *, void *);

static int is(const u16 *a, const u16 *b) {
  for (; *a && *a == *b; a++) b++;
  return *a == *b;
}

// The UEFI of a Jetson knows this wish (PcdCapsuleOnDiskSupport in Jetson.dsc.inc), and that of the virtual machine does not.
static status_t get_supported(const u16 *name, const guid_t *vendor, u32 *attributes, u64 *size, void *value) {
  status_t status = real_get(name, vendor, attributes, size, value);
  if (status == OK && is(name, u"OsIndicationsSupported")) *(u64 *)value |= 4;
  return status;
}

static status_t (*real_connect)(handle_t, handle_t *, devpath_t *, u8);
static u32 connects;

// Here all disks are there already. On a Jetson the program has to ask for them to see the others.
static status_t connect(handle_t handle, handle_t *drivers, devpath_t *path, u8 recursive) {
  connects = 1;
  return real_connect(handle, drivers, path, recursive);
}

static void reset(u32 type, status_t status, u64 size, void *data) {
  u64 wishes = 0;
  rt->reset = real_reset;
  get(u"OsIndications", &GLOBAL, &wishes, 8);
  say_number("FAKE reset type=", type), say_number(" wishes=", (u32)wishes), say_number(" connects=", connects), say("\n");
  rt->set(u"FakeWishes", &FAKE, 7, 8, &wishes);  // The UEFI of the virtual machine clears the real one at its start.
  real_reset(type, status, size, data);
}

static int accepted(void) {
  // FwPackageCheckTnSpec: as many fields as in the file, and each the same or empty.

  static const char file[] = "3767-000-0005--1-0-jetson-orin-nano-devkit-";
  char value[64] = {0};

  u64 size = sizeof(value) - 1;
  if (FAILED(rt->get(u"TegraPlatformCompatSpec", &NVIDIA, 0, &size, value))) return 0;
  const char *a = file, *b = value;
  while (1) {
    const char *x = a, *y = b;
    while (*x && *x != '-') x++;
    while (*y && *y != '-') y++;
    if (x != a && y != b && (x - a != y - b || !same(a, b, (u64)(x - a)))) return 0;
    if (!*x || !*y) return !*x && !*y;
    a = x + 1, b = y + 1;
  }
}

static file_t *root_of(handle_t device) {
  volume_t *volume;
  file_t *root;
  return FAILED(boot->protocol(device, &FILE_SYSTEM, (void **)&volume)) || FAILED(volume->open(volume, &root)) ? 0 : root;
}

// GetEfiSysPartitionFromActiveBootOption: the first boot partition in the boot order. BootNext is deleted before it looks, so it does not
// matter what this board was started from. The virtual machine has the disks in the order of their handles.
static file_t *first_boot_partition(handle_t own) {
  handle_t *handles;
  u64 count;
  if (FAILED(boot->handles(2, &BOOT_PARTITION, 0, &count, &handles))) return 0;
  for (u64 i = 0; i < count; i++)
    if (handles[i] != own) return root_of(handles[i]);
  return 0;
}

// As in CapsuleOnDisk of edk2: the request is taken back, every file of the folder is read into memory and deleted, and only then written.
// "Power cut" is a start on the old half after that, without an end of the writing. No power is cut here.
static void update(file_t *root, u32 *version, u32 *last, const scene_t *scene) {
  static u64 info_buffer[128];
  static u32 round;
  file_t *folder, *file;
  u64 size, wishes = 0;
  u8 digest[32], *data;
  sha_t sha;
  get(u"OsIndications", &GLOBAL, &wishes, 8);
  wishes &= ~4ull;
  rt->set(u"OsIndications", &GLOBAL, 7, 8, &wishes);
  rt->set(u"FakeWishes", &FAKE, 7, 8, &wishes);
  if (FAILED(root->open(root, &folder, u"\\EFI\\UpdateCapsule", MODE_READ | MODE_WRITE, 0))) { say("FAKE no folder\n"); return; }
  while (1) {
    file_info_t *info = (file_info_t *)info_buffer;
    size = sizeof(info_buffer);
    if (FAILED(folder->read(folder, &size, info_buffer)) || !size) break;
    if (info->attribute & ATTRIBUTE_DIRECTORY) continue;
    if (FAILED(folder->open(folder, &file, info->name, MODE_READ | MODE_WRITE, 0))) continue;
    size = info->file_size;
    boot->allocate(4, size, (void **)&data);
    if (FAILED(file->read(file, &size, data)) || size != info->file_size) { say("FAKE read error\n"); real_reset(2, OK, 0, 0); }
    sha_begin(&sha), sha_add(&sha, data, size), sha_end(&sha, digest);
    boot->release(data);
    file->remove(file);
    folder->seek(folder, 0);
    u32 which = 0;
    while (which < CAPSULES && !same(digest, capsules[which].sha256, 32)) which++;
    if (which == CAPSULES) { say("FAKE file unknown\n"); continue; }
    say_version("FAKE file ", capsules[which].version);
    last[0] = capsules[which].version, last[1] = 1;
    u32 cut = 0;
    get(u"FakeCut", &FAKE, &cut, 4);
    if (!accepted()) say("FAKE refused: not for this board\n"), last[1] = 3;
    else if (which && *version < capsules[which - 1].version) say("FAKE refused: too old for this file\n"), last[1] = 3;
    else if (scene->flags & FAILS) say("FAKE write fails\n");
    else if (scene->flags & POWER_CUT && !cut) cut = 1, rt->set(u"FakeCut", &FAKE, 7, 4, &cut), say("FAKE power cut\n"), last[0] = last[1] = 0;
    else if (scene->flags & FALLS_BACK && which) *version = scene->version, say("FAKE starts from its other half\n");
    else *version = capsules[which].version, last[1] = 0, say_version("FAKE written ", *version);
    round++;
  }
  say_number("FAKE files=", round), say("\n");
  rt->set(u"FakeVersion", &FAKE, 7, 4, version);
  rt->set(u"FakeLast", &FAKE, 7, 8, last);
  real_reset(0, OK, 0, 0);
}

static u32 length_of(const devpath_t *node) { return node->length[0] | node->length[1] << 8; }

status_t efi_main(handle_t self, system_t *system) {
  static struct { u32 count, limit; u64 version; resource_t entry[2]; } table;
  static char module[59];  // BoardId[13 + 1], ProductId[30 + 1], SerialNumber[15]: NVIDIABoardConfiguration.h
  static const u16 PROGRAM[] = u"\\EFI\\BOOT\\BOOTAA64.EFI";
  static const u16 OPTIONS[] = u"options-of-the-boot-order";
  sys = system, boot = system->boot, rt = system->runtime, real_reset = rt->reset;
  loaded_t *own, *loaded;
  handle_t *handles, ssd = 0, child;
  file_t *root, *file;
  scene_t scene;
  u64 count, size = sizeof(scene), wishes = 0;
  u32 version, last[2] = {0, 0}, starts = 0;
  boot->protocol(self, &LOADED, (void **)&own);
  root = root_of(own->device);
  root->open(root, &file, u"\\SCENE.BIN", MODE_READ, 0);
  file->read(file, &size, &scene);
  version = scene.version;
  get(u"FakeVersion", &FAKE, &version, 4), get(u"FakeLast", &FAKE, last, 8), get(u"FakeStarts", &FAKE, &starts, 4);
  starts++, rt->set(u"FakeStarts", &FAKE, 7, 4, &starts);
  say_number("\nFAKE start ", starts), say_version(" firmware ", version);
  // All disks, as a boot menu would. A Jetson itself connects only the one it starts.
  boot->handles(0, 0, 0, &count, &handles);
  for (u64 i = 0; i < count; i++) boot->connect(handles[i], 0, 0, 1);
  boot->release(handles);
  boot->handles(2, &FILE_SYSTEM, 0, &count, &handles);
  for (u64 i = 0; i < count && !ssd; i++)
    if (handles[i] != own->device && (root = root_of(handles[i])) && !FAILED(root->open(root, &file, PROGRAM, MODE_READ, 0))) ssd = handles[i];
  if (!ssd) { say("FAKE no SSD\n"); real_reset(2, OK, 0, 0); }
  get(u"FakeWishes", &FAKE, &wishes, 8);
  if (wishes & 4) {
    file_t *first = first_boot_partition(own->device);
    if (!first) { say("FAKE no boot partition\n"); real_reset(2, OK, 0, 0); }
    update(first, &version, last, &scene);
  }
  if (starts > 16) { say("FAKE too many starts\n"); real_reset(2, OK, 0, 0); }
  if (scene.flags & LEFTOVER && starts == 1) {
    file_t *old;
    u64 few = 5;
    root->open(root, &old, u"\\EFI\\UpdateCapsule", MODE_READ | MODE_WRITE | MODE_CREATE, ATTRIBUTE_DIRECTORY);
    root->open(root, &old, u"\\EFI\\UpdateCapsule\\another-long-name.capsule", MODE_READ | MODE_WRITE | MODE_CREATE, 0);
    old->write(old, &few, "older"), old->close(old);
  }

  if (scene.flags & OTHER_TRIES && starts == 1) {  // Of an SSD that this board had before
    tries_t tries = {{9, 9, 9, 9, 9, 9, 9, 9}, {3, 3}};
    rt->set(u"HlFirmwareTries", &OURS, 7, sizeof(tries), &tries);
  }
  if (!(scene.flags & UNSUPPORTED)) real_get = rt->get, rt->get = get_supported;

  static const char super[] = "3767-300-0005-E.1-1-1-jetson-orin-nano-devkit-super-";
  static const char other[] = "3767-300-0005-E.1-1-1-another-makers-board-";
  if (starts > 1) {}  // It stays as the program left it.
  else if (scene.flags & OTHER_BOARD) rt->set(u"TegraPlatformCompatSpec", &NVIDIA, 7, sizeof(other), other);
  else if (scene.flags & SUPER) rt->set(u"TegraPlatformCompatSpec", &NVIDIA, 7, sizeof(super), super);
  else if (!(scene.flags & NO_BOARD_VALUE)) rt->set(u"TegraPlatformCompatSpec", &NVIDIA, 7, sizeof(super) - 6, "3767-300-0005-E.1-1-1-jetson-orin-nano-devkit-");
  if (!(scene.flags & NO_TABLE)) {
    table.count = table.limit = 2, table.version = 1;
    table.entry[0].version = 0x270000;  // Of something else, to be ignored
    table.entry[1] = (resource_t){NVIDIA_FIRMWARE, 1, version, scene.lowest, 0, last[0], last[1]};
    ((status_t(*)(const guid_t *, void *))boot->install_table)(&RESOURCES, &table);
  }
  if (!(scene.flags & NO_MODULE)) {
    memcpy(module, scene.part + 5, 13);
    memcpy(module + 14, scene.part, 30);
    handle_t handle = 0;
    ((status_t(*)(handle_t *, const guid_t *, u32, void *))boot->install[0])(&handle, &NVIDIA_MODULE, 0, module);
  }
  if (scene.carrier[0]) {
    static char carrier[59];
    memcpy(carrier, scene.carrier + 5, 13);
    memcpy(carrier + 14, scene.carrier, 30);
    handle_t handle = 0;
    ((status_t(*)(handle_t *, const guid_t *, u32, void *))boot->install[0])(&handle, &NVIDIA_CARRIER, 0, carrier);
  }
  rt->reset = reset, real_connect = boot->connect, boot->connect = connect;

  const devpath_t *path;
  static u8 whole[512];
  boot->protocol(ssd, &DEVICE_PATH, (void **)&path);
  u32 at = 0;
  for (const devpath_t *node = path; node->type != 0x7f; node = (const devpath_t *)((const u8 *)node + length_of(node))) {
    memcpy(whole + at, node, length_of(node));
    at += length_of(node);
  }
  whole[at] = 4, whole[at + 1] = 4, whole[at + 2] = 4 + sizeof(PROGRAM), whole[at + 3] = 0;
  memcpy(whole + at + 4, PROGRAM, sizeof(PROGRAM));
  at += 4 + sizeof(PROGRAM);
  whole[at] = 0x7f, whole[at + 1] = 0xff, whole[at + 2] = 4, whole[at + 3] = 0;
  status_t status = boot->load(1, self, (devpath_t *)whole, 0, 0, &child);
  if (FAILED(status)) { say_number("FAKE cannot load ", (u32)status), say("\n"); real_reset(2, OK, 0, 0); }
  boot->protocol(child, &LOADED, (void **)&loaded);
  loaded->options = (void *)OPTIONS, loaded->options_size = sizeof(OPTIONS);
  status = boot->start(child, 0, 0);
  say_number("FAKE returned ", (u32)status), say("\n");
  if (scene.flags & LINUX_FAILS && version != scene.version) {
    say("FAKE Linux does not start, back to the other half\n");
    rt->set(u"FakeVersion", &FAKE, 7, 4, &scene.version);
    real_reset(0, OK, 0, 0);
  }
  real_reset(2, OK, 0, 0);
  return OK;
}
