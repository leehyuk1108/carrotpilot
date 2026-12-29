// Runs before NVIDIA's boot program (L4TLauncher) on an SSD that a comma made.
//
// A Jetson Orin Nano with an old boot firmware cannot start that SSD at all. This looks at the firmware version first. An old
// developer kit gets NVIDIA's own update files handed to its UEFI, which checks their signature, writes them into the half of the
// flash that is not in use, and starts again. Every other board, and every kind of trouble, goes on to NVIDIA's boot program as if
// this were not here.
//
// How NVIDIA's own installer does it: edk2-nvidia, Silicon/NVIDIA/Application/L4TLauncher/L4TPreIsoInstaller.c (r39.2.2-updates).
// Build with build.py. The result is checked in as hlboot.efi.
#include "efi.h"
#include "decide.h"

static const guid_t LOADED = {0x5b1b31a1, 0x9562, 0x11d2, {0x8e, 0x3f, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t DEVICE_PATH = {0x09576e91, 0x6d3f, 0x11d2, {0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t FILE_SYSTEM = {0x964e5b22, 0x6459, 0x11d2, {0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t BLOCK_IO = {0x964e5b21, 0x6459, 0x11d2, {0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b}};
static const guid_t GLOBAL = {0x8be4df61, 0x93ca, 0x11d2, {0xaa, 0x0d, 0x00, 0xe0, 0x98, 0x03, 0x2b, 0x8c}};
static const guid_t RESOURCES = {0xb122a263, 0x3661, 0x4f68, {0x99, 0x29, 0x78, 0xf8, 0xb0, 0xd6, 0x21, 0x80}};
static const guid_t NVIDIA = {0x781e084c, 0xa330, 0x417c, {0xb6, 0x78, 0x38, 0xe6, 0x96, 0x38, 0x0c, 0xb9}};
static const guid_t NVIDIA_FIRMWARE = {0xbf0d4599, 0x20d4, 0x414e, {0xb2, 0xc5, 0x35, 0x95, 0xb1, 0xcd, 0xa4, 0x02}};
static const guid_t NVIDIA_MODULE = {0x3f465b0c, 0x05c4, 0x418b, {0xa2, 0x51, 0xc7, 0x55, 0xb0, 0xbc, 0x6f, 0xd7}};
static const guid_t NVIDIA_CARRIER = {0x69947f28, 0x0dd1, 0x4635, {0xbb, 0xe9, 0x04, 0xb1, 0xe5, 0x34, 0x76, 0x9c}};
static const guid_t BOOT_PARTITION = {0xc12a7328, 0xf81f, 0x11d2, {0xba, 0x4b, 0x00, 0xa0, 0xc9, 0x3e, 0xc9, 0x3b}};
static const guid_t OURS = {0xdf67a43f, 0x8b04, 0x47a8, {0xb8, 0x9a, 0x2d, 0x15, 0x4c, 0xb8, 0x8d, 0x6c}};

#define STORED 7u  // Non-volatile, boot and runtime access
#define CAPSULE_ON_DISK 4ull
#define CHUNK (1u << 20)
#define HISTORY 8
static const u16 LAUNCHER[] = u"\\EFI\\HL\\LAUNCHER.EFI";
static const u16 STATUS_FILE[] = u"\\EFI\\HL\\STATUS.TXT";
static const u16 DISK_FILE[] = u"\\EFI\\HL\\DISK.ID";
static const u16 UPDATE_FOLDER[] = u"\\EFI\\UpdateCapsule";
static const u16 UPDATE_FILE[] = u"\\EFI\\UpdateCapsule\\HLPILOT.CAP";
static const u16 UPDATE_NAME[] = u"HLPILOT.CAP";
// What both files accept, whatever the revision of the module. Linux writes its own value here at every start.
static const char BOARD_VALUE[] = "3767-000-0005--1--jetson-orin-nano-devkit-";

static system_t *sys;
static boot_t *boot;
static runtime_t *rt;

// The compiler may call these on its own.
void *memcpy(void *to, const void *from, u64 size) {
  volatile u8 *a = to;
  const u8 *b = from;
  while (size--) *a++ = *b++;
  return to;
}

void *memset(void *to, int value, u64 size) {
  volatile u8 *a = to;
  while (size--) *a++ = (u8)value;
  return to;
}

static void say(const char *words) {
  u16 line[128];
  u32 at = 0;
  if (!sys->out) return;
  for (; *words && at < 124; words++) {
    if (*words == '\n') line[at++] = '\r';
    line[at++] = (u8)*words;
  }
  line[at] = 0;
  sys->out->print(sys->out, line);
}

static void say_version(u32 version) {
  char words[24] = {0};
  text_t text = {words, words + sizeof(words) - 1};
  add_version(&text, version);
  say(words);
}

// ---- Variables

static status_t get(const u16 *name, const guid_t *vendor, void *value, u64 size) {
  u64 found = size;
  status_t status = rt->get(name, vendor, 0, &found, value);
  return FAILED(status) ? status : found == size ? OK : ABORTED;
}

// Read back, because everything after it counts on the value. A variable that somebody else made in another way is left alone.
static int set(const u16 *name, const guid_t *vendor, const void *value, u64 size) {
  u8 now[64];
  u32 attributes = 0;
  u64 found = sizeof(now);
  status_t status = rt->get(name, vendor, &attributes, &found, now);
  if (status == OK && attributes == STORED && found == size && same(now, value, size)) return 1;
  if (status == NOT_FOUND ? 0 : (FAILED(status) && status != TOO_SMALL) || attributes != STORED) return 0;
  if (FAILED(rt->set(name, vendor, STORED, size, value))) return 0;
  return get(name, vendor, now, size) == OK && same(now, value, size);
}

static void unset(const u16 *name, const guid_t *vendor) { rt->set(name, vendor, 0, 0, 0); }

// ---- Files

static file_t *root_of(handle_t device) {
  volume_t *volume;
  file_t *root;
  if (FAILED(boot->protocol(device, &FILE_SYSTEM, (void **)&volume)) || FAILED(volume->open(volume, &root))) return 0;
  return root;
}

static file_t *open(file_t *root, const u16 *name, u64 mode, u64 attributes) {
  file_t *file;
  return root && !FAILED(root->open(root, &file, name, mode, attributes)) ? file : 0;
}

// Whether nothing is there now.
static int gone(file_t *root, const u16 *name) {
  file_t *file;
  status_t status = root->open(root, &file, name, MODE_READ | MODE_WRITE, 0);
  if (!FAILED(status)) return file->remove(file) == OK;
  return status == NOT_FOUND;
}

static int read(file_t *file, void *data, u64 size) {
  u64 done = size;
  return !FAILED(file->read(file, &done, data)) && done == size;
}

// Whether the rest of the file is exactly this. "to" gets a copy.
static int right(file_t *file, const capsule_t *capsule, u8 *buffer, file_t *to) {
  sha_t sha;
  u8 digest[32];
  u64 left = capsule->size, size;
  if (!file || FAILED(file->seek(file, 0))) return 0;
  sha_begin(&sha);
  while (left) {
    size = left < CHUNK ? left : CHUNK;
    if (!read(file, buffer, size)) return 0;
    sha_add(&sha, buffer, size);
    if (to) {
      u64 done = size;
      if (FAILED(to->write(to, &done, buffer)) || done != size) return 0;
    }
    left -= size;
  }
  size = 1;
  if (FAILED(file->read(file, &size, buffer)) || size) return 0;
  sha_end(&sha, digest);
  return same(digest, capsule->sha256, 32);
}

static u32 length_of(const devpath_t *node) { return node->length[0] | node->length[1] << 8; }

// Bytes in front of the partition, so of the disk itself. 0 when this is not a partition.
static u32 disk_part(const devpath_t *path) {
  const u8 *start = (const u8 *)path;
  while (path->type != 0x7f && length_of(path) >= 4) {
    if (path->type == 4 && path->subtype == 1) return (u32)((const u8 *)path - start);
    path = (const devpath_t *)((const u8 *)path + length_of(path));
  }
  return 0;
}

static const devpath_t *path_of(handle_t handle) {
  devpath_t *path;
  return FAILED(boot->protocol(handle, &DEVICE_PATH, (void **)&path)) ? 0 : path;
}

// The update file, from the other partition of this same disk. The firmware may not have looked at that one yet.
static file_t *source(handle_t device, const u16 *name, file_t **volume) {
  const devpath_t *own = path_of(device);
  u32 size = own ? disk_part(own) : 0;
  u8 *copy;
  handle_t disk, *handles;
  u64 count;
  if (!size || FAILED(boot->allocate(4, size + 4, (void **)&copy))) return 0;
  for (u32 i = 0; i < size; i++) copy[i] = ((const u8 *)own)[i];
  copy[size] = 0x7f, copy[size + 1] = 0xff, copy[size + 2] = 4, copy[size + 3] = 0;
  devpath_t *rest = (devpath_t *)copy;
  if (!FAILED(boot->locate_path(&BLOCK_IO, &rest, &disk))) boot->connect(disk, 0, 0, 1);
  file_t *file = 0;
  if (!FAILED(boot->handles(2, &FILE_SYSTEM, 0, &count, &handles))) {
    for (u64 i = 0; i < count && !file; i++) {
      const devpath_t *path = path_of(handles[i]);
      if (handles[i] == device || !path || disk_part(path) != size || !same(path, copy, size)) continue;
      file_t *root = root_of(handles[i]);
      file = open(root, name, MODE_READ, 0);
      if (file) *volume = root;
      else if (root) root->close(root);
    }
    boot->release(handles);
  }
  boot->release(copy);
  return file;
}

static int same_name(const u16 *a, const u16 *b) {
  for (; *a && *a == *b; a++) b++;
  return *a == *b;
}

// Everything in this folder is handed to the UEFI. Whether only our file is there, of this size, or nothing at all with size 0.
static int only(file_t *root, u64 expected) {
  static u64 buffer[128];
  file_t *folder;
  status_t status = root->open(root, &folder, UPDATE_FOLDER, MODE_READ, 0);
  if (FAILED(status)) return status == NOT_FOUND && !expected;
  int found = 0, good = 0;
  for (u32 round = 0; round < 64; round++) {
    file_info_t *info = (file_info_t *)buffer;
    u64 size = sizeof(buffer);
    if (FAILED(folder->read(folder, &size, buffer))) break;
    if (!size) { good = found == !!expected; break; }  // The end of the list was seen.
    if (info->attribute & ATTRIBUTE_DIRECTORY) {
      if (same_name(info->name, u".") || same_name(info->name, u"..")) continue;
      break;
    }
    if (!expected || found++ || !same_name(info->name, UPDATE_NAME) || info->file_size != expected ||
        !(info->attribute & (ATTRIBUTE_ARCHIVE | ATTRIBUTE_SYSTEM))) break;  // The UEFI takes no others.
  }
  folder->close(folder);
  return good;
}

// ---- What this board is

static char board_value[128];  // What is stored for the UEFI now
static u64 board_size;         // 0: nothing

static void look(facts_t *facts, file_t *root) {
  file_t *file = open(root, DISK_FILE, MODE_READ, 0);
  if (!file || !read(file, facts->disk, 8)) facts->trouble = WHY_FILE;
  if (file) file->close(file);
  status_t status = get(u"HlFirmwareTries", &OURS, &facts->tries, sizeof(facts->tries));
  if (status == NOT_FOUND) memset(&facts->tries, 0, sizeof(facts->tries));
  else if (status != OK) facts->trouble = WHY_SETTING;
  for (u64 i = 0; i < sys->config_count; i++) {
    if (!same(&sys->config[i].guid, &RESOURCES, 16)) continue;
    const resources_t *table = sys->config[i].table;
    if (!table || table->version != 1 || table->count > 128) continue;  // Not a table that anybody can count on
    for (u32 n = 0; n < table->count; n++) {
      const resource_t *entry = &table->entries[n];
      if (!same(&entry->class_, &NVIDIA_FIRMWARE, 16)) continue;
      facts->version = entry->version, facts->lowest = entry->lowest;
      facts->last_version = entry->last_version, facts->last_status = entry->last_status;
      break;
    }
  }
  // A short name of 13 characters comes first, then the whole number as it is printed on the module: TEGRA_EEPROM_BOARD_INFO, the same
  // from r35.3.1 to r35.6.2.
  const char *part;
  char carrier[10];
  if (!FAILED(boot->locate(&NVIDIA_MODULE, 0, (void **)&part)) && part) board_name(part + 14, facts->board);
  // Most boards do not say what the module sits on. One that names another carrier than NVIDIA's needs its maker's firmware.
  if (!FAILED(boot->locate(&NVIDIA_CARRIER, 0, (void **)&part)) && part && !(board_name(part + 14, carrier) && same(carrier, "3768-", 5)))
    facts->trouble = WHY_CARRIER;
  board_size = sizeof(board_value);
  status = rt->get(u"TegraPlatformCompatSpec", &NVIDIA, 0, &board_size, board_value);
  if (status != OK) board_size = 0;
  if (status == TOO_SMALL || (status == OK && !kit_name(board_value, board_size))) facts->trouble = WHY_CARRIER;
  else if (status != OK && status != NOT_FOUND) facts->trouble = WHY_SETTING;
}

static void write_status(file_t *root, const facts_t *facts, const plan_t *plan) {
  static char blocks[HISTORY * STATUS_BLOCK], now[STATUS_BLOCK];
  file_t *file = open(root, STATUS_FILE, MODE_READ | MODE_WRITE, 0);
  if (!file) return;
  describe(now, facts, plan);
  // Only over what is there, so nothing of the file system itself changes, and not again when it says the same.
  if (read(file, blocks, sizeof(blocks)) && !same(blocks, now, STATUS_BLOCK) && !FAILED(file->seek(file, 0))) {
    for (u32 i = sizeof(blocks); i-- > STATUS_BLOCK;) blocks[i] = blocks[i - STATUS_BLOCK];
    for (u32 i = 0; i < STATUS_BLOCK; i++) blocks[i] = now[i];
    u64 size = sizeof(blocks);
    file->write(file, &size, blocks);
    file->flush(file);
  }
  file->close(file);
}

// ---- The update

// The UEFI does not go back to the disk that it started from (CoDClearCapsuleOnDiskFlag deletes BootNext before it looks for one), but
// takes the first boot partition of its boot order, and deletes the files of the folder there. So there may be no other one.
static int alone(handle_t device) {
  handle_t *handles;
  u64 count;
  int mine = 0, others = 0;
  if (FAILED(boot->handles(0, 0, 0, &count, &handles))) return 0;
  for (u64 i = 0; i < count; i++) boot->connect(handles[i], 0, 0, 1);  // Every disk, as the UEFI does for its boot menu
  boot->release(handles);
  if (FAILED(boot->handles(2, &BOOT_PARTITION, 0, &count, &handles))) return 0;
  for (u64 i = 0; i < count; i++) handles[i] == device ? mine++ : others++;
  boot->release(handles);
  return mine && !others;
}

// All that comes later is known to be there before the first thing is changed: with half of it the board would end between two versions.
static int complete(handle_t device, file_t *root, u32 first, u8 *buffer) {
  file_t *file = open(root, LAUNCHER, MODE_READ, 0), *volume;
  int good = file && read(file, buffer, 64) && buffer[0] == 'M' && buffer[1] == 'Z';
  if (file) file->close(file);
  for (u32 i = first; i < CAPSULES && good; i++) {
    file = source(device, capsules[i].file, &volume);
    good = right(file, &capsules[i], buffer, 0);
    if (file) file->close(file), volume->close(volume);
  }
  return good;
}

static int copy(handle_t device, file_t *root, const capsule_t *capsule, u8 *buffer) {
  file_t *volume, *from, *to = open(root, UPDATE_FOLDER, MODE_READ | MODE_WRITE | MODE_CREATE, ATTRIBUTE_DIRECTORY);
  if (!to) return 0;
  to->close(to);
  if (!(from = source(device, capsule->file, &volume))) return 0;
  to = open(root, UPDATE_FILE, MODE_READ | MODE_WRITE | MODE_CREATE, ATTRIBUTE_ARCHIVE);
  int good = to && right(from, capsule, buffer, to);
  if (to) {
    good = !FAILED(to->flush(to)) && good;
    good = !FAILED(to->close(to)) && good;
  }
  from->close(from), volume->close(volume);
  to = good ? open(root, UPDATE_FILE, MODE_READ, 0) : 0;
  good = right(to, capsule, buffer, 0);
  if (to) to->close(to);
  return good && only(root, capsule->size);
}

// Returns why it could not, with everything as it was. The request itself comes last, after the copy was read back and is right.
static u32 prepare(handle_t device, file_t *root, const facts_t *facts, u32 capsule) {
  u8 *buffer = 0;
  u64 wishes = 0, supported = 0;
  tries_t tries = {{0}, {0}};
  status_t status = get(u"OsIndications", &GLOBAL, &wishes, 8);
  if (status == NOT_FOUND) wishes = 0;
  else if (status != OK) return WHY_SETTING;
  if (wishes & CAPSULE_ON_DISK) return WHY_BUSY;  // The UEFI would have done it before it came here. Not our request.
  // A UEFI without support would start again and again for a request that it never takes back.
  if (get(u"OsIndicationsSupported", &GLOBAL, &supported, 8) != OK || !(supported & CAPSULE_ON_DISK)) return WHY_LOWEST;
  // Counted before everything that takes long or could hang: the UEFI ends a program after five minutes, and that has to end some day, too.
  for (u32 i = 0; i < 8; i++) tries.disk[i] = facts->disk[i];
  for (u32 i = 0; i < CAPSULES; i++) tries.count[i] = tried(facts, i) + (i == capsule);
  u32 why = WHY_NONE;
  int asked = 0;
  if (!set(u"HlFirmwareTries", &OURS, &tries, sizeof(tries))) why = WHY_SETTING;
  else if (!alone(device)) why = WHY_DISKS;
  else if (!only(root, 0)) why = WHY_BUSY;
  else if (FAILED(boot->allocate(4, CHUNK, (void **)&buffer))) buffer = 0, why = WHY_DISK;
  else if (!complete(device, root, capsule, buffer)) why = WHY_FILE;
  else if (!copy(device, root, &capsules[capsule], buffer)) why = WHY_DISK;
  else if (!set(u"TegraPlatformCompatSpec", &NVIDIA, BOARD_VALUE, sizeof(BOARD_VALUE))) why = WHY_SETTING;
  else {
    u64 more = wishes | CAPSULE_ON_DISK;
    if (!set(u"OsIndications", &GLOBAL, &more, 8)) {
      why = WHY_SETTING;
      rt->set(u"OsIndications", &GLOBAL, STORED, 8, &wishes);
      asked = get(u"OsIndications", &GLOBAL, &more, 8) != OK || (more & CAPSULE_ON_DISK);
    }
  }
  if (buffer) boot->release(buffer);
  if (!why) return WHY_NONE;
  gone(root, UPDATE_FILE);
  // As it was, also when nothing was there
  if (why == WHY_SETTING) rt->set(u"TegraPlatformCompatSpec", &NVIDIA, board_size ? STORED : 0, board_size, board_size ? board_value : 0);
  if (asked) return why;  // The request may still be there and cost one more start, so this one counts.
  u32 before = 0;  // It was not tried. The reason that is shown stays the true one.
  tries.count[capsule]--;
  for (u32 i = 0; i < CAPSULES; i++) before += tries.count[i];
  if (before) set(u"HlFirmwareTries", &OURS, &tries, sizeof(tries));
  else unset(u"HlFirmwareTries", &OURS);
  return why;
}

static void check(handle_t device, file_t *root) {
  static facts_t facts;
  look(&facts, root);
  plan_t plan = decide(&facts);
  // The tries stay when the board is ready: if Linux does not start with the new firmware, the board goes back to the old one.
  // A copy that no UEFI took. Whoever asks for another update one day must not get this one with it.
  if (!gone(root, UPDATE_FILE) && plan.state == STATE_UPDATE) plan = refuse(WHY_DISK);
  write_status(root, &facts, &plan);  // Before an update: a reset in the middle leaves a trace.
  if (plan.state == STATE_UPDATE) {
    say("\nHL Pilot: the boot firmware of this Jetson is "), say_version(facts.version), say(", too old for this SSD.\n");
    say("Updating to "), say_version(capsules[plan.capsule].version), say(". It takes up to 15 minutes and restarts by itself.\n");
    say("DO NOT TURN OFF THE POWER.\n");
    u32 why = prepare(device, root, &facts, plan.capsule);
    if (!why) {
      boot->stall(3000000);
      rt->reset(1, OK, 0, 0);  // Warm, as NVIDIA's installer does. It does not come back.
      why = WHY_SETTING;
    }
    plan = refuse(why);
    write_status(root, &facts, &plan);
  }
  if (plan.state == STATE_REFUSED && facts.version && facts.version < ENOUGH) {
    say("\nHL Pilot: the boot firmware of this Jetson is "), say_version(facts.version), say(", too old for this SSD.\n");
    say("It was not updated: "), say(REASONS[plan.why]), say(".\n");
    say("Plug the SSD into the comma and open the web settings to see why.\n");
    boot->stall(10000000);
  }
}

// ---- NVIDIA's boot program

static status_t launch(handle_t self, const loaded_t *own) {
  const devpath_t *device = path_of(own->device);
  const u8 *from = (const u8 *)device;
  u32 size = 0;
  u8 *path;
  handle_t child;
  loaded_t *loaded;
  if (!device) return NOT_FOUND;
  for (const devpath_t *node = device; node->type != 0x7f && length_of(node) >= 4; node = (const devpath_t *)(from + size)) size += length_of(node);
  status_t status = boot->allocate(4, size + 4 + sizeof(LAUNCHER) + 4, (void **)&path);
  if (FAILED(status)) return status;
  for (u32 i = 0; i < size; i++) path[i] = from[i];
  u8 *node = path + size;
  u32 length = 4 + sizeof(LAUNCHER);
  node[0] = 4, node[1] = 4, node[2] = (u8)length, node[3] = (u8)(length >> 8);  // A file
  for (u32 i = 0; i < sizeof(LAUNCHER); i++) node[4 + i] = ((const u8 *)LAUNCHER)[i];
  node += length;
  node[0] = 0x7f, node[1] = 0xff, node[2] = 4, node[3] = 0;
  status = boot->load(0, self, (devpath_t *)path, 0, 0, &child);
  boot->release(path);
  if (FAILED(status)) return status;
  // The same words that the boot order had for it
  if (!FAILED(boot->protocol(child, &LOADED, (void **)&loaded))) loaded->options = own->options, loaded->options_size = own->options_size;
  status = boot->start(child, 0, 0);
  boot->unload(child);
  return status;
}

status_t efi_main(handle_t self, system_t *system) {
  loaded_t *own;
  sys = system, boot = system->boot, rt = system->runtime;
  status_t status = boot->protocol(self, &LOADED, (void **)&own);
  if (FAILED(status)) return status;
  file_t *root = root_of(own->device);
  if (root) {
    check(own->device, root);
    root->close(root);
  }
  status = launch(self, own);
  if (FAILED(status)) say("\nHL Pilot: NVIDIA's boot program did not start.\n");
  return status;
}
